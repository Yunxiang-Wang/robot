import attrs
import rclpy

LOG_LEVEL=rclpy.logging.LoggingSeverity.INFO

@attrs.define(slots=False, auto_attribs=False)
class JoyServiceConfig:     #手柄运行在wsl的服务端
    service_adds = attrs.field(default="0.0.0.0")
    service_port = attrs.field(default="8765")



# 收到手柄数据： {'left_col': 0.0, 'left_line': 0.0, 'right_col': 0.0, 'right_line': 0.0, 'A': 0, 'B': 0, 'X': 0, 'Y': 0, 'L1': 0, 'R1': 0, 'L2': 0, 'R2': 0}
@attrs.define(slots=False, auto_attribs=False)
class JoyReadConfig:     #手柄运行在wsl的服务端
    node_name=attrs.field(default="joy_read")
    joy_topic = attrs.field(default="/cmd_vel")
    adds = attrs.field(default="0.0.0.0")
    port = attrs.field(default="8765")
    log_level = attrs.field(default=rclpy.logging.LoggingSeverity.DEBUG)
