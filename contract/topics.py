"""Nombres y tipos de los topics entre nodos. Detalle y ejemplos en topics.md."""

GESTURE_COMMAND = "/gesture/command"  # std_msgs/String: "0".."6" | "STOP"
DOMINO_REQUEST = "/domino/request"    # std_msgs/Int8: número 0-6
DOMINO_REPORT = "/domino/report"      # std_msgs/String: JSON
ROBOT_STATE = "/robot/state"          # std_msgs/String: "READY" | "BUSY", cada 1 s
SYSTEM_STATUS = "/system/status"      # std_msgs/String: JSON {node, level, text}

STRING = "std_msgs/String"
INT8 = "std_msgs/Int8"

ROSBRIDGE_PORT = 9090
LEVELS = ("INFO", "WARN", "ERROR")
