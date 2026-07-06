#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use defmt::info;
use embassy_executor::Spawner;
use embassy_net::{Config as NetConfig, Runner, Stack, StackResources};
use embassy_time::{Duration, Timer};
use esp_hal::{
    clock::CpuClock,
    gpio::{Level, Output, OutputConfig},
    timer::timg::TimerGroup,
    uart::{Config as UartConfig, Uart, UartTx},
};
use esp_radio::wifi::{Config as WifiConfig, Interface, sta::StationConfig};
use panic_rtt_target as _;
use static_cell::StaticCell;

extern crate alloc;

// This creates a default app-descriptor required by the esp-idf bootloader.
esp_bootloader_esp_idf::esp_app_desc!();

// 类型别名：WiFi 驱动设备（STA interface）
type WifiDriver = Interface<'static>;

// 静态存储 embassy-net 网络栈和资源
static RESOURCES: StaticCell<StackResources<3>> = StaticCell::new();
static STACK: StaticCell<Stack<'static>> = StaticCell::new();

/// 网络栈运行任务（对应 C++ 无，Embassy 特有）
#[embassy_executor::task]
async fn net_task(mut runner: Runner<'static, WifiDriver>) {
    runner.run().await
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // generator version: 1.3.0
    rtt_target::rtt_init_defmt!();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    // 保留引脚（模块内部使用）
    let _ = peripherals.GPIO27;
    let _ = peripherals.GPIO28;
    let _ = peripherals.GPIO29;
    let _ = peripherals.GPIO30;
    let _ = peripherals.GPIO31;
    let _ = peripherals.GPIO32;
    let _ = peripherals.GPIO33;
    let _ = peripherals.GPIO34;
    let _ = peripherals.GPIO35;
    let _ = peripherals.GPIO36;
    let _ = peripherals.GPIO37;

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 73744);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    let sw_interrupt =
        esp_hal::interrupt::software::SoftwareInterruptControl::new(peripherals.SW_INTERRUPT);
    esp_rtos::start(timg0.timer0, sw_interrupt.software_interrupt0);

    info!("Embassy initialized!");

    // ─── WiFi 初始化（对应 C++ init_wifi()）─────────────────────────────────────
    let (mut wifi_controller, interfaces) =
        esp_radio::wifi::new(peripherals.WIFI, Default::default())
            .expect("Failed to initialize Wi-Fi controller");

    let station = interfaces.station;

    // ─── Embassy-net 网络栈初始化 ─────────────────────────────────────────────────
    let resources = RESOURCES.init(StackResources::new());
    let (stack, runner) = embassy_net::new(
        station,
        NetConfig::dhcpv4(Default::default()),
        resources,
        // 随机种子：实际产品中应使用硬件 RNG；此处使用固定值
        0xDEAD_BEEF_CAFE_1234,
    );
    let stack_ref: &'static Stack<'static> = STACK.init(stack);

    // ─── 舵机 UART 初始化（对应 C++ init_servo() + g_uart2 + DE/nRE 引脚）──────────
    // UART1 TX=GPIO17，RS-485 DE=GPIO18（对应 C++ BSP_IO_PORT_01_PIN_13，高电平=发送使能）
    //                   RS-485 nRE=GPIO19（对应 C++ BSP_IO_PORT_01_PIN_12，低电平=禁止接收）
    // 波特率 115200（HiWonder 总线舵机协议）
    let servo_uart_tx = UartTx::new(
        peripherals.UART1,
        UartConfig::default().with_baudrate(115_200),
    )
    .expect("UART1 config error")
    .with_tx(peripherals.GPIO17)
    .into_async();

    // DE 初始为低电平（禁止发送），nRE 初始为高电平（使能接收）
    let servo_de_pin = Output::new(peripherals.GPIO18, Level::Low, OutputConfig::default());
    let servo_nre_pin = Output::new(peripherals.GPIO19, Level::High, OutputConfig::default());

    // ─── 音频 UART 初始化（对应 C++ AudioTask::begin() + g_uart5）──────────────────
    // UART2 TX=GPIO16，RX=GPIO15
    // 波特率 9600（对应 C++ UART5 配置）
    let audio_uart = Uart::new(
        peripherals.UART2,
        UartConfig::default().with_baudrate(9_600),
    )
    .expect("UART2 config error")
    .with_tx(peripherals.GPIO16)
    .with_rx(peripherals.GPIO15)
    .into_async();

    // ─── 摄像头 UART 初始化（对应 C++ CameraModule::init() + g_uart4）──────────────
    // UART0 TX=GPIO43，RX=GPIO44
    // 波特率 115200（摄像头模组 AT 命令）
    let camera_uart = Uart::new(
        peripherals.UART0,
        UartConfig::default().with_baudrate(115_200),
    )
    .expect("UART0 config error")
    .with_tx(peripherals.GPIO43)
    .with_rx(peripherals.GPIO44)
    .into_async();

    // ─── WiFi 连接（对应 C++ wifi->connect("HONOR", "8888888888")）──────────────
    info!("Connecting to WiFi...");
    let wifi_config = WifiConfig::Station(
        StationConfig::default()
            .with_ssid("HONOR")
            .with_password("8888888888".into()),
    );
    wifi_controller
        .set_config(&wifi_config)
        .expect("WiFi config error");
    wifi_controller
        .connect_async()
        .await
        .expect("WiFi connect error");
    info!("WiFi connected!");

    // ─── 等待 DHCP IP 地址（对应 C++ enable_dhcp + 连接后等待）──────────────────
    stack_ref.wait_config_up().await;
    info!("IP acquired: {:?}", stack_ref.config_v4());

    // ─── 启动 Embassy 任务 ────────────────────────────────────────────────────────
    spawner.spawn(net_task(runner).unwrap());
    spawner.spawn(robot_move::monitor::monitor_task().unwrap());
    spawner.spawn(robot_move::camera::camera_task(camera_uart).unwrap());
    spawner.spawn(robot_move::servo::servo_task(servo_uart_tx, servo_de_pin, servo_nre_pin).unwrap());
    spawner.spawn(robot_move::audio::audio_task(audio_uart).unwrap());
    spawner.spawn(robot_move::controller::controller_task(stack_ref).unwrap());

    info!("All tasks spawned - system running");

    // main 任务保持活跃，维持 wifi_controller 生命周期
    loop {
        Timer::after(Duration::from_secs(60)).await;
    }
}
