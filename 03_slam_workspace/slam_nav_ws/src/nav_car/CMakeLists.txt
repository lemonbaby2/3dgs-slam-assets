# =============================================================================
# CMakeLists.txt —— 只是把 worlds/ models/ launch/ config/ urdf/ scripts/
# 原样安装到 install/nav_car/share/nav_car/ 下
# =============================================================================
# ★ 为什么不能"直接在源码目录里跑 launch"？
#    launch 文件里写的是 get_package_share_directory('nav_car')，
#    这个函数只认 install/ 下的副本。不安装 → 路径指空 → 启动即报
#    "No such file or directory"，但错误信息不会告诉你是没装。
# =============================================================================
cmake_minimum_required(VERSION 3.8)
project(nav_car)

find_package(ament_cmake REQUIRED)

# 目录整体安装（config/ urdf/ worlds/ rviz/ 都要，少一个就有一类文件找不到）
install(DIRECTORY config urdf worlds rviz
        DESTINATION share/${PROJECT_NAME})

# 模型要装到 models/nav_car/ 下，保持 model://nav_car 的查找结构
install(DIRECTORY models/
        DESTINATION share/${PROJECT_NAME}/models)

# launch 文件
install(DIRECTORY launch
        DESTINATION share/${PROJECT_NAME})

# Python 脚本：装成可执行，并且把 shebang 换成当前 Python 解释器
# （不改 shebang 的话，用 conda/venv 的学生会跑错解释器，报 rclpy 找不到）
install(DIRECTORY scripts/
        DESTINATION lib/${PROJECT_NAME}
        USE_SOURCE_PERMISSIONS
        FILE_PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE
                         GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)

# ---- 06_plots.py 说明 ----
# 绘图脚本依赖 matplotlib/numpy，不是 ROS 依赖，所以不写进 package.xml。
# 但它要能直接 `ros2 run nav_car 06_plots.py` 调用，就一并装成可执行。
# 若学生没装 matplotlib，脚本会自动退化成 ASCII 轨迹图，不会直接崩。

# 地图目录（学生保存的地图放这里，便于版本管理）
install(DIRECTORY maps/
        DESTINATION share/${PROJECT_NAME}
        OPTIONAL)

ament_package()
