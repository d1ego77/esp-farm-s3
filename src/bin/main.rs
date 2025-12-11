#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]

use alloc::{
    borrow::ToOwned,
    string::{String, ToString},
};
use embassy_executor::Spawner;
use embassy_net::{Runner, Stack, tcp::TcpSocket};
use embassy_time::{Duration, Timer};
use esp_hal::{
    Blocking,
    analog::adc::Adc,
    peripherals::{FLASH, GPIO8, RMT},
    rmt::PulseCode,
    timer::timg::TimerGroup,
};
use esp_hal::{
    analog::adc::AdcPin,
    clock::CpuClock,
    peripherals::{ADC1, GPIO6, GPIO38},
};

use embedded_storage::Storage;
use esp_hal_smartled::SmartLedsAdapter;
use esp_println::println;
use esp_radio::wifi::{
    ClientConfig, ModeConfig, ScanConfig, WifiController, WifiDevice, WifiEvent, WifiStaState,
};
use esp_storage::FlashStorage;
use heapless::{String as HString, format};
use log::info;
use rgb::Grb;
use smart_leds::SmartLedsWrite;

use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::channel::Channel;

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {}
}

macro_rules! mk_static {
    ($t:ty,$val:expr) => {{
        static STATIC_CELL: static_cell::StaticCell<$t> = static_cell::StaticCell::new();
        #[deny(unused_attributes)]
        let x = STATIC_CELL.uninit().write(($val));
        x
    }};
}

extern crate alloc;

const SSID: &str = "Diego";
const PASSWORD: &str = "Diego777";
const VERSION: u32 = 21;
const ESP32_PORT: u16 = 8080;
const A: u8 = 192;
const B: u8 = 168;
const C: u8 = 100;
const D: u8 = 185;
const LEVEL: u8 = 15;
const BIN_FILE_NAME: &str = "esp-farm-s3-ota.bin";
// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

static CHANNEL_LED_COLOR: Channel<CriticalSectionRawMutex, u32, 4> = Channel::new();
static CHANNEL_UPDATE: Channel<CriticalSectionRawMutex, u32, 4> = Channel::new();

#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // generator version: 1.0.1
    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 65536);

    let timg0 = TimerGroup::new(peripherals.TIMG0);

    esp_rtos::start(timg0.timer0);

    info!("Embassy initialized!");

    //Init RGB Task control
    spawner
        .spawn(rgb_control(peripherals.RMT, peripherals.GPIO38))
        .ok();
    //
    //  Light sensor
    //
    //--------------------------
    let mut light_sensor: LightSensor = LightSensor::new(peripherals.GPIO6, peripherals.ADC1);
    let mut sensor_light_manager: SensorManager = SensorManager::new(&mut light_sensor, "Lux");

    //
    // Wifi init starting.....
    //
    // -------------------------
    let radio_init = &*mk_static!(
        esp_radio::Controller<'static>,
        esp_radio::init().expect("Failed to initialize Wi-Fi/BLE controller")
    );

    let (wifi_controller, interfaces) =
        esp_radio::wifi::new(&radio_init, peripherals.WIFI, Default::default())
            .expect("Failed to initialize Wi-Fi controller");

    let wifi_interface = interfaces.sta;

    // Init wifi conection task
    spawner.spawn(connection(wifi_controller)).ok();

    //Init network configuration
    let config = embassy_net::Config::dhcpv4(Default::default());
    let rng = esp_hal::rng::Rng::new();
    let seed = (rng.random() as u64) << 32 | rng.random() as u64;

    let (stack, runner) = embassy_net::new(
        wifi_interface,
        config,
        mk_static!(
            embassy_net::StackResources<3>,
            embassy_net::StackResources::<3>::new()
        ),
        seed,
    );

    spawner.spawn(net_task(runner)).ok();

    loop {
        if stack.is_link_up() {
            break;
        }
        Timer::after(Duration::from_millis(500)).await;
    }

    info!("Version: {}", VERSION);
    info!("Waiting to get IP address...");
    CHANNEL_LED_COLOR.send(0).await;
    Timer::after(Duration::from_millis(50)).await;

    loop {
        if let Some(config) = stack.config_v4() {
            info!("Got IP: {}", config.address);
            break;
        }
        Timer::after(Duration::from_millis(500)).await;
    }
    Timer::after(Duration::from_secs(2)).await;
    CHANNEL_LED_COLOR.send(1).await;
    // WIFI started -------------------------------------------------------
    let check_update_stack = stack.clone();

    spawner
        .spawn(check_update(peripherals.FLASH, check_update_stack))
        .ok();

    let stack_version = stack.clone();

    spawner.spawn(check_version(stack_version)).ok();

    let mut rx_buffer = [0; 4096];
    let mut tx_buffer = [0; 4096];

    loop {
        Timer::after(Duration::from_millis(20)).await;

        let mut socket = TcpSocket::new(stack, &mut rx_buffer, &mut tx_buffer);

        socket.accept(ESP32_PORT).await.unwrap();
        socket.set_timeout(Some(embassy_time::Duration::from_secs(10)));

        let mut buf = [0; 1024];

        loop {
            let bytes = match socket.read(&mut buf).await {
                Ok(0) => {
                    break;
                }
                Ok(bytes) => {
                    // Read light sensor
                    // Read internal processor temperature
                    let request = get_request(&buf, bytes);
                    let request_data = get_request_data(&request);
                    let response = process_request(
                        request_data,
                        // &mut led_sensor_manager,
                        &mut sensor_light_manager
                    );
                    socket.write(response.as_bytes()).await.ok();
                    bytes
                }
                Err(e) => {
                    info!("Error: {:?}", e);
                    break;
                }
            };
            info!("Respuesta {}", core::str::from_utf8(&buf[..bytes]).unwrap());
            socket.close();
            break;
        }

        Timer::after(Duration::from_millis(20)).await;
    }
}

#[embassy_executor::task]
async fn rgb_control(rmt: RMT<'static>, gpio8: GPIO38<'static>) {
    //
    // RgbLed component
    //
    //--------------------------
    let mut rmt_buffer = esp_hal_smartled::smart_led_buffer!(1);
    let mut led = RGBLedComponent::new(rmt, gpio8, &mut rmt_buffer);
    let mut led_sensor_manager: SensorManager = SensorManager::new(&mut led, "Led");

    loop {
        let val = CHANNEL_LED_COLOR.receive().await;

        match val {
            1 => led_sensor_manager.set_value("hue=48&sat=255&val=255"),
            2 => led_sensor_manager.set_value("hue=170&sat=255&val=255"),
            3 => led_sensor_manager.set_value("hue=127&sat=255&val=255"),
            4 => led_sensor_manager.set_value("hue=191&sat=255&val=255"),
            _ => led_sensor_manager.set_value("hue=0&sat=255&val=255"),
        }
        info!("Recibido: {}", val);
    }
}

#[embassy_executor::task]
async fn check_version(stack: Stack<'static>) {
    let mut rx_update_buf = [0; 8192];
    let mut tx_update_buf = [0; 8192];

    let mut socket = TcpSocket::new(stack, &mut rx_update_buf, &mut tx_update_buf);
    socket.set_keep_alive(Some(Duration::from_secs(15)));

    let remote_endpoint = (core::net::Ipv4Addr::new(A, B, C, D), 80);

    let mut update = false;
    loop {
        println!("connecting...");
        if let Err(e) = socket.connect(remote_endpoint).await {
            println!("connect error: {:?}", e);
            continue;
        }

        println!("connected!");

        let request = b"GET /version.html HTTP/1.0\r\nHost: 192.168.100.56\r\n\r\n";
        if let Err(e) = socket.write(request).await {
            println!("write error: {:?}", e);
            Timer::after(Duration::from_secs(5)).await;
            continue;
        }

        let mut buf = [0; 4096];
        let mut headers_done = false;
        let mut is_404 = false;

        loop {
            let n = match socket.read(&mut buf).await {
                Ok(0) => {
                    println!("read EOF");
                    break;
                }
                Ok(n) => n,
                Err(e) => {
                    println!("read error: {:?}", e);
                    break;
                }
            };

            let data = &buf[..n];

            // ===============================
            // 1️⃣ PROCESAR HEADERS
            // ===============================
            let payload = if !headers_done {
                if let Ok(text) = core::str::from_utf8(data) {
                    if text.starts_with("HTTP/1.1 404") || text.starts_with("HTTP/1.0 404") {
                        println!("❌ ERROR 404 - ARCHIVO NO EXISTE");
                        is_404 = true;
                    } else if text.starts_with("HTTP/1.1 200") || text.starts_with("HTTP/1.0 200") {
                        println!("✅ HTTP 200 OK");
                    }

                    // Buscar fin de headers
                    if let Some(pos) = text.find("\r\n\r\n") {
                        headers_done = true;
                        &data[pos + 4..]
                    } else {
                        continue;
                    }
                } else {
                    continue;
                }
            } else {
                data
            };

            socket.flush().await.unwrap();
            socket.close();

            // ===============================
            // 2️⃣ LEER HTML (NO BIN)
            // ===============================
            if !payload.is_empty() {
                if let Ok(html) = core::str::from_utf8(payload) {
                    let version: u32 = html
                        .replace("\n", "")
                        .replace("\r", "")
                        .replace("<html><head></head><body>", "")
                        .replace("</body></html>", "")
                        .trim()
                        .parse()
                        .unwrap_or(0);
                    println!("Version del server: {}", version);
                    if version > VERSION {
                        update = true;
                        break;
                    }
                } else {
                    println!("⚠️ Datos no UTF-8");
                }
            }
        }

        if update {
            drop(socket);
            println!("Updating...");
            Timer::after_secs(5).await;
            CHANNEL_UPDATE.send(1).await;
            break;
        }
        if is_404 {
            println!("Reintentando en 10 segundos...");
            Timer::after_secs(10).await;
        } else {
            println!("Lectura de HTML terminada ✅");
            Timer::after_secs(5).await;
        }
    }
}

#[embassy_executor::task]
async fn check_update(flash: FLASH<'static>, stack: Stack<'static>) {
    let mut rx_update_buf = [0; 8192];
    let mut tx_update_buf = [0; 8192];

    let mut flash = FlashStorage::new(flash);
    let mut buffer = [0u8; esp_bootloader_esp_idf::partitions::PARTITION_TABLE_MAX_LEN];
    let mut done = false;
    loop {
        let _ = CHANNEL_UPDATE.receive().await;

        if !done {
            done = true;
            let mut socket = TcpSocket::new(stack, &mut rx_update_buf, &mut tx_update_buf);
            socket.set_keep_alive(Some(Duration::from_secs(15)));

            let remote_endpoint = (core::net::Ipv4Addr::new(192, 168, 100, 185), 80);

            if let Err(e) = socket.connect(remote_endpoint).await {
                println!("connect error: {:?}", e);
                continue;
            }

            CHANNEL_LED_COLOR.send(2).await;
            println!("Flashing image...");

            let pt =
                esp_bootloader_esp_idf::partitions::read_partition_table(&mut flash, &mut buffer)
                    .unwrap();

            for part in pt.iter() {
                println!("{:?}", part);
            }
            println!("Currently booted partition {:?}", pt.booted_partition());

            let mut ota =
                esp_bootloader_esp_idf::ota_updater::OtaUpdater::new(&mut flash, &mut buffer)
                    .unwrap();

            let current = ota.selected_partition().unwrap();
            println!(
                "Current image state {:?} (only relevant if the bootloader was built with auto-rollback support)",
                ota.current_ota_state()
            );

            println!("currently selected partition {:?}", current);

            if let Ok(state) = ota.current_ota_state() {
                if state == esp_bootloader_esp_idf::ota::OtaImageState::New
                    || state == esp_bootloader_esp_idf::ota::OtaImageState::PendingVerify
                {
                    println!("Changed state to valid");
                    ota.set_current_ota_state(esp_bootloader_esp_idf::ota::OtaImageState::Valid)
                        .unwrap();
                }
            }

            let (mut next_app_partition, part_type) = ota.next_partition().unwrap();

            // ✅ EL GET SE ENVÍA UNA SOLA VEZ
            let request = b"GET /esp-farm-ota.bin HTTP/1.0\r\nHost: 192.168.100.56\r\n\r\n";
            let request2: HString<1024> = format!(
                "GET /{} HTTP/1.0\r\nHost: 192.168.100.56\r\n\r\n",
                BIN_FILE_NAME
            )
            .unwrap();
            if let Err(e) = socket.write(request2.as_bytes()).await {
                println!("write error: {:?}", e);
                Timer::after(Duration::from_secs(5)).await;
                continue;
            }
            Timer::after(Duration::from_secs(5)).await;

            let mut buf = [0; 4096];
            let mut offset = 0u32;
            let mut headers_done = false;
            let mut sector = 0;
            loop {
                let n = match socket.read(&mut buf).await {
                    Ok(0) => {
                        println!("read EOF");
                        break;
                    }
                    Ok(n) => n,
                    Err(e) => {
                        println!("read error: {:?}", e);
                        break;
                    }
                };

                let data = &buf[..n];

                // ✅ Saltar headers HTTP
                let payload = if !headers_done {
                    if let Some(pos) = data.windows(4).position(|w| w == b"\r\n\r\n") {
                        headers_done = true;
                        &data[pos + 4..]
                    } else {
                        continue;
                    }
                } else {
                    data
                };

                println!("Received {} bytes", payload.len());

                println!("Writing offset {} len {}", offset, payload.len());

                match next_app_partition.write(offset, payload) {
                    Ok(_) => println!("Chunk written"),
                    Err(e) => {
                        println!("❌ Error writing flash at offset {}: {:?}", offset, e);
                        break;
                    }
                }

                offset += payload.len() as u32;

                // ✅ Dejar respirar la pila TCP (OBLIGATORIO)
                embassy_time::Timer::after_millis(1).await;
            }

            println!("Activating partition...");
            match ota.activate_next_partition() {
                Ok(_) => {
                    println!("Next Partition activated");
                }
                Err(_) => {
                    println!("ERROR activating partition");
                }
            }

            ota.set_current_ota_state(esp_bootloader_esp_idf::ota::OtaImageState::New)
                .unwrap();
            socket.flush().await.ok();
            println!("Descarga finalizada: {} bytes", offset);

            CHANNEL_LED_COLOR.send(3).await;
            println!("Reiniciando...");
            Timer::after(Duration::from_secs(2)).await;

            esp_hal::rom::software_reset();
        }
    }
}

#[embassy_executor::task]
async fn check_update2(
    boot_button: esp_hal::gpio::Input<'static>,
    flash: FLASH<'static>,
    stack: Stack<'static>,
) {
    let mut rx_update_buf = [0; 8192];
    let mut tx_update_buf = [0; 8192];

    let mut flash = FlashStorage::new(flash);
    let mut buffer = [0u8; esp_bootloader_esp_idf::partitions::PARTITION_TABLE_MAX_LEN];
    loop {
        println!("Boot Button: {}", boot_button.is_low());
        if !boot_button.is_low() {
            println!("cheking {}", boot_button.is_low());
            Timer::after(Duration::from_secs(5)).await;
            continue;
        }

        CHANNEL_LED_COLOR.send(2).await;
        println!("Flashing image...");

        let pt = esp_bootloader_esp_idf::partitions::read_partition_table(&mut flash, &mut buffer)
            .unwrap();

        for part in pt.iter() {
            println!("{:?}", part);
        }
        println!("Currently booted partition {:?}", pt.booted_partition());

        let mut ota =
            esp_bootloader_esp_idf::ota_updater::OtaUpdater::new(&mut flash, &mut buffer).unwrap();

        let current = ota.selected_partition().unwrap();
        println!(
            "Current image state {:?} (only relevant if the bootloader was built with auto-rollback support)",
            ota.current_ota_state()
        );

        println!("currently selected partition {:?}", current);

        if let Ok(state) = ota.current_ota_state() {
            if state == esp_bootloader_esp_idf::ota::OtaImageState::New
                || state == esp_bootloader_esp_idf::ota::OtaImageState::PendingVerify
            {
                println!("Changed state to valid");
                ota.set_current_ota_state(esp_bootloader_esp_idf::ota::OtaImageState::Valid)
                    .unwrap();
            }
        }

        let (mut next_app_partition, part_type) = ota.next_partition().unwrap();
        Timer::after(Duration::from_secs(5)).await;

        let mut socket = TcpSocket::new(stack, &mut rx_update_buf, &mut tx_update_buf);
        socket.set_keep_alive(Some(Duration::from_secs(15)));

        let remote_endpoint = (core::net::Ipv4Addr::new(192, 168, 100, 56), 80);

        println!("connecting...");
        if let Err(e) = socket.connect(remote_endpoint).await {
            println!("connect error: {:?}", e);
            continue;
        }

        println!("connected!");

        // ✅ EL GET SE ENVÍA UNA SOLA VEZ
        let request = b"GET /esp-farm-ota.bin HTTP/1.0\r\nHost: 192.168.100.56\r\n\r\n";
        if let Err(e) = socket.write(request).await {
            println!("write error: {:?}", e);
            continue;
        }

        let mut buf = [0; 4096];
        let mut offset = 0u32;
        let mut headers_done = false;
        let mut sector = 0;
        loop {
            let n = match socket.read(&mut buf).await {
                Ok(0) => {
                    println!("read EOF");
                    break;
                }
                Ok(n) => n,
                Err(e) => {
                    println!("read error: {:?}", e);
                    break;
                }
            };

            let data = &buf[..n];

            // ✅ Saltar headers HTTP
            let payload = if !headers_done {
                if let Some(pos) = data.windows(4).position(|w| w == b"\r\n\r\n") {
                    headers_done = true;
                    &data[pos + 4..]
                } else {
                    continue;
                }
            } else {
                data
            };

            println!("Received {} bytes", payload.len());

            println!("Writing offset {} len {}", offset, payload.len());

            match next_app_partition.write(offset, payload) {
                Ok(_) => println!("Chunk written"),
                Err(e) => {
                    println!("❌ Error writing flash at offset {}: {:?}", offset, e);
                    break;
                }
            }

            offset += payload.len() as u32;

            // ✅ Dejar respirar la pila TCP (OBLIGATORIO)
            embassy_time::Timer::after_millis(1).await;
        }

        println!("Activating partition...");
        match ota.activate_next_partition() {
            Ok(_) => {
                println!("Next Partition activated");
            }
            Err(_) => {
                println!("ERROR activating partition");
            }
        }

        ota.set_current_ota_state(esp_bootloader_esp_idf::ota::OtaImageState::New)
            .unwrap();
        socket.flush().await.ok();
        println!("Descarga finalizada: {} bytes", offset);

        CHANNEL_LED_COLOR.send(3).await;
        Timer::after(Duration::from_secs(5)).await;
    }
}

fn get_request(buf: &[u8; 1024], request_size: usize) -> String {
    let request = core::str::from_utf8(&buf[..request_size]).unwrap();
    request.to_owned()
}

fn process_request(
    request_data: HttpRequest,
    // rgb_led_manager: &mut SensorManager,
    light_sensor_manager: &mut SensorManager
) -> HString<1024> {
    println!(
        "Request_data: method {} - path {}",
        request_data.method, request_data.path
    );

    let response = if request_data.method.eq_ignore_ascii_case("GET") {
        match request_data.path.as_str() {
            "/" => http_response(
                200,
                "text/html; charset=utf-8",
                "<html><head></head><body>Hola desde ESP-C6</body>",
            ),
            "/rgb" => {
                // rgb_led_manager.set_value(&request_data.parameters);
                let resp: HString<1024> = format!("{}", "0").unwrap();
                resp
            }
            "/light" => {
                let resp = light_sensor_manager.get_response();
                resp
            }
            _ => http_response(
                200,
                "text/html; charset=utf-8",
                "<html><head></head><body>Not Found</body></html>",
            ),
        }
    } else {
        http_response(
            500,
            "text/html; charset=utf-8",
            "<html><head></head><body>Bad Request</body></html>",
        )
    };
    println!("respuesta: {}", response);
    response
}

fn get_request_data(request: &str) -> HttpRequest {
    let mut parts = request.split_whitespace();
    let method = match parts.next() {
        Some(method) => method,
        _ => "UNKNOW",
    };
    info!("Method: {}", method);

    let (path, parameters) = match parts.next() {
        Some(full_path) => {
            if full_path.contains("?") {
                let mut parts = full_path.split("?").into_iter();
                let path = match parts.next() {
                    Some(path) => path,
                    None => "/",
                };
                let parameters = match parts.last() {
                    Some(parameters) => parameters,
                    None => "",
                };
                (path, parameters)
            } else {
                (full_path, "")
            }
        }
        _ => ("/", ""),
    };

    info!("Path: {}", path);
    info!("Parameters: {}", parameters);
    HttpRequest::new(method, path, &parameters)
}

#[embassy_executor::task]
async fn run(
    boot_button: esp_hal::gpio::Input<'static>,
    flash: FLASH<'static>,
    ota_image: &'static mut [u8],
) {
    let mut flash = FlashStorage::new(flash);
    let mut buffer = [0u8; esp_bootloader_esp_idf::partitions::PARTITION_TABLE_MAX_LEN];
    let pt =
        esp_bootloader_esp_idf::partitions::read_partition_table(&mut flash, &mut buffer).unwrap();
    // List all partitions - this is just FYI
    for part in pt.iter() {
        println!("{:?}", part);
    }
    println!("Currently booted partition {:?}", pt.booted_partition());

    println!("PASO 0");
    let mut ota =
        esp_bootloader_esp_idf::ota_updater::OtaUpdater::new(&mut flash, &mut buffer).unwrap();
    println!("PASO 1");
    let current = ota.selected_partition().unwrap();
    println!(
        "current image state {:?} (only relevant if the bootloader was built with auto-rollback support)",
        ota.current_ota_state()
    );

    println!("currently selected partition {:?}", current);

    if let Ok(state) = ota.current_ota_state() {
        if state == esp_bootloader_esp_idf::ota::OtaImageState::New
            || state == esp_bootloader_esp_idf::ota::OtaImageState::PendingVerify
        {
            println!("changed state to valid");
            ota.set_current_ota_state(esp_bootloader_esp_idf::ota::OtaImageState::Valid)
                .unwrap();
        }
    }

    let mut done = false;

    loop {
        println!("Estado {}", boot_button.is_low());
        if boot_button.is_low() && !done {
            done = true;
            println!("Flashing image to");

            let (mut next_app_partition, part_type) = ota.next_partition().unwrap();

            println!("Flashing image to {:?}", part_type);

            // write to the app partition
            for (sector, chunk) in ota_image.chunks(4096).enumerate() {
                println!("Writing sector {sector}...");

                next_app_partition
                    .write((sector * 4096) as u32, chunk)
                    .unwrap();
            }

            println!("Changing OTA slot and setting the state to NEW");

            match ota.activate_next_partition() {
                Ok(_) => {
                    println!("Next Partition activated");
                }
                Err(_) => {
                    println!("ERROR activating partition");
                }
            }

            ota.set_current_ota_state(esp_bootloader_esp_idf::ota::OtaImageState::New)
                .unwrap();
        }
        Timer::after(Duration::from_millis(500)).await;
    }
}

#[embassy_executor::task]
async fn connection(mut controller: WifiController<'static>) {
    info!("start connection task");
    info!("Device capabilities: {:?}", controller.capabilities());
    loop {
        match esp_radio::wifi::sta_state() {
            WifiStaState::Connected => {
                // wait until we're no longer connected
                controller.wait_for_event(WifiEvent::StaDisconnected).await;
                Timer::after(Duration::from_millis(5000)).await
            }
            _ => {}
        }
        if !matches!(controller.is_started(), Ok(true)) {
            let client_config = ModeConfig::Client(
                ClientConfig::default()
                    .with_ssid(SSID.into())
                    .with_password(PASSWORD.into()),
            );
            controller.set_config(&client_config).unwrap();
            info!("Starting wifi");
            controller.start_async().await.unwrap();
            info!("Wifi started!");

            info!("Scan");
            let scan_config = ScanConfig::default().with_max(10);
            let result = controller
                .scan_with_config_async(scan_config)
                .await
                .unwrap();
            for ap in result {
                info!("{:?}", ap);
            }
        }
        info!("About to connect...");

        match controller.connect_async().await {
            Ok(_) => info!("Wifi connected!"),
            Err(e) => {
                info!("Failed to connect to wifi: {e:?}");
                Timer::after(Duration::from_millis(5000)).await
            }
        }
    }
}

#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, WifiDevice<'static>>) {
    runner.run().await
}

struct HttpRequest {
    method: String,
    path: String,
    parameters: String,
}

impl HttpRequest {
    fn new(method: &str, path: &str, parameters: &str) -> Self {
        info!(
            "Method: {} - Path: {} - Parameters: {}",
            method, path, parameters
        );

        Self {
            method: method.to_owned(),
            path: path.to_owned(),
            parameters: parameters.to_owned(),
        }
    }
    fn parameters(&self) -> impl Iterator<Item = &str> {
        let values = self.parameters.split("&").into_iter();
        values
    }
}

fn http_response(status: u16, content_type: &str, body: &str) -> HString<1024> {
    format!(
        "HTTP/1.1 {} OK\r\n{}Content-Type: {}\r\nContent-Length: {}\r\n\r\n{}",
        status,
        cors_headers(),
        content_type,
        body.len(),
        body
    )
    .unwrap()
}
fn cors_headers() -> &'static str {
    // Puedes ajustar los valores si quieres restringir orígenes o métodos
    "Access-Control-Allow-Origin: *\r\nAccess-Control-Allow-Methods: GET, POST, OPTIONS\r\nAccess-Control-Allow-Headers: Content-Type\r\n"
}

trait Sensor {
    fn get_info(&mut self) -> String;
    fn set_value(&mut self, values: String);
}

///
///  Ligth sensor
///
struct LightSensor<'a> {
    pin: AdcPin<GPIO6<'a>, ADC1<'a>>,
    adc1: Adc<'a, ADC1<'a>, Blocking>,
}
impl<'a> LightSensor<'a> {
    fn new(gpio6: GPIO6<'a>, adc1: ADC1<'a>) -> Self {
        let mut adc1_config = esp_hal::analog::adc::AdcConfig::new();
        let pin = adc1_config.enable_pin(gpio6, esp_hal::analog::adc::Attenuation::_11dB);
        LightSensor {
            adc1: esp_hal::analog::adc::Adc::new(adc1, adc1_config),
            pin: pin,
        }
    }
}
impl<'a> Sensor for LightSensor<'a> {
    fn get_info(&mut self) -> String {
        match nb::block!(self.adc1.read_oneshot(&mut self.pin)) {
            Ok(val) => val.to_string(),
            Err(_) => "0".to_string(),
        }
    }

    fn set_value(&mut self, values: String) {
        todo!()
    }
}

///
/// RGB Component
///
struct RGBLedComponent<'ch, Color = Grb<u8>> {
    led: SmartLedsAdapter<'ch, 25, Color>,
}

impl<'ch> RGBLedComponent<'ch, Grb<u8>> {
    fn new(rmt: RMT<'ch>, gpio8: GPIO38<'ch>, rmt_buffer: &'ch mut [PulseCode; 25]) -> Self {
        let rmt: esp_hal::rmt::Rmt<'_, esp_hal::Blocking> = {
            let frequency: esp_hal::time::Rate = esp_hal::time::Rate::from_mhz(80);
            esp_hal::rmt::Rmt::new(rmt, frequency)
        }
        .expect("Failed to initialize RMT");

        let rmt_channel = rmt.channel0;

        let led = esp_hal_smartled::SmartLedsAdapter::new(rmt_channel, gpio8, rmt_buffer);
        Self { led }
    }
    fn set_color(&mut self, hue: u8, sat: u8, val: u8) {
        let color = smart_leds::hsv::Hsv { hue, sat, val };
        let data: rgb::RGB8;
        let level = LEVEL;

        //color.hue = 247;
        // // Convert from the HSV color space (where we can easily transition from one
        // // color to the other) to the RGB color space that we can then send to the LED
        data = smart_leds::hsv::hsv2rgb(color);
        // // When sending to the LED, we do a gamma correction first (see smart_leds docs
        // // for details <https://docs.rs/smart-leds/latest/smart_leds/struct.Gamma.html>)
        // // and then limit the brightness level to 10 out of 255 so that the output
        // // is not too bright.
        self.led
            .write(smart_leds::brightness(
                smart_leds::gamma([data].into_iter()),
                level,
            ))
            .unwrap();
    }
    fn off(&mut self) {
        let color = smart_leds::hsv::Hsv {
            hue: 0,
            sat: 0,
            val: 0,
        };
        let data: rgb::RGB8;
        let level = 20;

        data = smart_leds::hsv::hsv2rgb(color);
        self.led
            .write(smart_leds::brightness(
                smart_leds::gamma([data].into_iter()),
                level,
            ))
            .unwrap();
    }
}

impl<'ch> Sensor for RGBLedComponent<'ch> {
    fn get_info(&mut self) -> String {
        todo!()
    }

    fn set_value(&mut self, values: String) {
        println!("valor: {}", values);

        let mut parts = values.split("&").into_iter();
        let hue = match parts.next() {
            Some(path) => path
                .split("=")
                .last()
                .unwrap_or("0")
                .parse::<u8>()
                .unwrap_or_default(),
            None => 0,
        };
        let sat = match parts.next() {
            Some(path) => path
                .split("=")
                .last()
                .unwrap_or("0")
                .parse::<u8>()
                .unwrap_or_default(),
            None => 0,
        };
        let val = match parts.next() {
            Some(path) => path
                .split("=")
                .last()
                .unwrap_or("0")
                .parse::<u8>()
                .unwrap_or_default(),
            None => 0,
        };
        println!("Hue{}, sat{}, val{}", hue, sat, val);
        self.set_color(hue, sat, val);
    }
}

//
// Sensor manager
//
struct SensorManager<'a> {
    id: String,
    sensor: &'a mut dyn Sensor,
}
impl<'a> SensorManager<'a> {
    fn new(sensor: &'a mut dyn Sensor, id: &str) -> Self {
        Self {
            id: id.to_owned(),
            sensor,
        }
    }
    fn get_response(&mut self) -> HString<1024> {
        let ligth_response: HString<1024> = format!(
            "<html><head></head><body><p> {}: {} </p></body></html>",
            self.id,
            self.sensor.get_info()
        )
        .unwrap();
        http_response(200, "text/html; charset=utf-8", ligth_response.as_str())
    }
    fn set_value(&mut self, value: &str) {
        self.sensor.set_value(value.to_owned());
    }
}
