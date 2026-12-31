"""按 Dummy REF C++ 的 JSON 输出顺序重建完整真机 descriptor。"""

import json


def build_descriptor(streaming=False, standby_power=False, rgb_ring=False):
    """streaming=True 时按流式固件在 robot 末尾追加 stream_* 端点（336～350）。"""
    standby_power = standby_power or rgb_ring
    next_id = 1

    def prop(name, value_type, access="rw"):
        nonlocal next_id
        item = {
            "name": name,
            "id": next_id,
            "type": value_type,
            "access": access,
        }
        next_id += 1
        return item

    def function(name, inputs=(), output_type=None):
        nonlocal next_id
        item = {
            "name": name,
            "id": next_id,
            "type": "function",
            "inputs": [],
            "outputs": [],
        }
        next_id += 1
        for input_name, value_type in inputs:
            item["inputs"].append(prop(input_name, value_type))
        if output_type is not None:
            item["outputs"].append(prop("result", output_type))
        return item

    def motor_object(name):
        members = [
            prop("angle", "float", "r"),
            function("reboot"),
            function("get_temperature", output_type="uint32"),
            function("set_enable_temperature", (("enable", "bool"),)),
            function("erase_configs"),
            function("set_enable", (("enable", "bool"),)),
            function("set_position_with_time", (
                ("pos", "float"), ("time", "float"))),
            function("set_position", (("pos", "float"),)),
            function("set_velocity", (("vel", "float"),)),
            function("set_velocity_limit", (("vel", "float"),)),
            function("set_current", (("current", "float"),)),
            function("set_current_limit", (("current", "float"),)),
            function("set_node_id", (("id", "uint32"),)),
            function("set_acceleration", (("acc", "float"),)),
            function("apply_home_offset"),
            function("do_calibration"),
            function("set_enable_on_boot", (("enable", "bool"),)),
            function("set_dce_kp", (("vel", "int32"),)),
            function("set_dce_kv", (("vel", "int32"),)),
            function("set_dce_ki", (("vel", "int32"),)),
            function("set_dce_kd", (("vel", "int32"),)),
            function("set_enable_stall_protect", (("enable", "bool"),)),
            function("update_angle"),
        ]
        return {"name": name, "type": "object", "members": members}

    root = [
        {"name": "", "id": 0, "type": "json", "access": "r"},
        prop("serial_number", "uint64", "r"),
        function("get_temperature", output_type="float"),
        function("get_voltage", output_type="float"),
    ]
    robot = [
        function("calibrate_home_offset"),
        function("homing"),
        function("resting"),
    ]
    for index in range(1, 7):
        robot.append(motor_object("joint_%d" % index))
    robot.append(motor_object("joint_all"))
    robot.append({
        "name": "hand",
        "type": "object",
        "members": [
            function("set_angle", (("angle", "float"),)),
            function("set_enable", (("enable", "bool"),)),
            function("set_current_limit", (("current", "float"),)),
        ],
    })
    robot.extend([
        function("reboot"),
        function("set_enable", (("enable", "bool"),)),
        function("set_rgb_enable", (("enable", "bool"),)),
        function("set_rgb_mode", (("mode", "uint32"),)),
        function("move_j", (
            ("j1", "float"), ("j2", "float"), ("j3", "float"),
            ("j4", "float"), ("j5", "float"), ("j6", "float")),
            "bool"),
        function("move_l", (
            ("x", "float"), ("y", "float"), ("z", "float"),
            ("a", "float"), ("b", "float"), ("c", "float")),
            "bool"),
        function("set_joint_speed", (("speed", "float"),)),
        function("set_joint_acc", (("acc", "float"),)),
        function("set_command_mode", (("mode", "uint32"),)),
        {
            "name": "tuning",
            "type": "object",
            "members": [
                function("set_tuning_freq_amp", (
                    ("freq", "float"), ("amp", "float"))),
                function("set_tuning_flag", (("flag", "uint8"),)),
            ],
        },
    ])
    assert next_id == 336
    if streaming or standby_power:
        # 与 firmware/dummy-ref-core-fw/Robot/instances/dummy_robot.h 的追加顺序一致
        robot.extend([
            function("stream_begin", (
                ("timeout_ms", "uint32"), ("max_vel", "float"),
                ("max_acc", "float")), "bool"),
            function("stream_end"),
            prop("stream_exchange", "raw"),
            prop("stream_state", "raw"),
            prop("stream_lead_s", "float"),
            prop("stream_catch_up", "float"),
            prop("stream_fault", "uint32", "r"),
            prop("stream_accepted", "uint32", "r"),
            prop("stream_rejected", "uint32", "r"),
            prop("stream_watchdog", "uint32", "r"),
            prop("stream_clamped", "uint32", "r"),
        ])
        assert next_id == 351
        if standby_power:
            robot.append(prop("standby_power", "raw"))
            assert next_id == 352
            if rgb_ring:
                robot.append(prop("rgb_brightness", "raw"))
                assert next_id == 353
    root.append({"name": "robot", "type": "object", "members": robot})
    return json.dumps(root, separators=(",", ":")).encode("ascii")
