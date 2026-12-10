# Garage 雷达退出补丁

ADEV 的 Velodyne 插件在后台线程循环中访问 `nh_->ok()`。原析构顺序先释放 `nh_`，再等待该线程退出。补丁保留节点句柄到线程结束，避免关闭世界时访问已经释放的对象。补丁只涉及析构函数。

在课程仓库根目录执行 `bash scripts/build_garage_lidar.sh`。脚本从并列的 ADEV 检出复制插件源文件，在本仓库的 `build/garage_lidar` 编译。雷达模型、点云计算和传感器频率均沿用 ADEV 配置。
