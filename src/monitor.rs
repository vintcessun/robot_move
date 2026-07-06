// 监控任务模块
// 移植自 C++ MonitorTask，定期打印运行时状态（原版每5秒打印堆使用情况）。
// Embassy/esp-alloc 版本输出心跳日志；如需精确堆统计可扩展此处。

use defmt::info;
use embassy_time::{Duration, Timer};

/// 监控任务（Embassy task），对应 C++ MonitorTask::run()
#[embassy_executor::task]
pub async fn monitor_task() {
    info!("[monitor] task started");
    loop {
        info!("[monitor] system alive");
        Timer::after(Duration::from_secs(5)).await;
    }
}
