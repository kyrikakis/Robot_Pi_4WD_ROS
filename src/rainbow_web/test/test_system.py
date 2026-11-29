from rainbow_web.system import (cpu_percent, cpu_times, executable, meminfo, process_label,
                                program_processes, throttled, tree_ticks, wifi)

STAT_1 = """cpu  100 0 100 800 0 0 0 0 0 0
cpu0 25 0 25 200 0 0 0 0 0 0
cpu1 25 0 25 200 0 0 0 0 0 0
intr 1 2 3
"""
STAT_2 = """cpu  200 0 200 1400 0 0 0 0 0 0
cpu0 75 0 75 250 0 0 0 0 0 0
cpu1 25 0 25 400 0 0 0 0 0 0
"""


def test_cpu_percent():
    a, b = cpu_times(STAT_1), cpu_times(STAT_2)
    assert len(a) == 3
    assert cpu_percent(a, b) == [25, 67, 0]
    assert cpu_percent(a, a) == [None, None, None]


def test_meminfo():
    text = 'MemTotal:  8257536 kB\nMemFree: 100 kB\nMemAvailable:  5449728 kB\n'
    assert meminfo(text) == (2742, 8064)


def test_throttled():
    assert throttled(0) == ([], [])
    now, past = throttled(0xf0000)
    assert now == [] and past == ['under-voltage', 'clock capped', 'throttled',
                                  'soft temp limit']
    assert throttled(0x50005) == (['under-voltage', 'throttled'],
                                  ['under-voltage', 'throttled'])


def test_wifi():
    text = """Inter-| sta-|   Quality        |   Discarded packets
 face | tus | link level noise |  nwid  crypt   frag  retry   misc | beacon | 22
 wlan0: 0000   48.  -62.  -256        0      0      0  95047      0        0
"""
    assert wifi(text) == (48, -62)
    assert wifi(text, 'wlan1') is None


def test_tree_ticks():
    table = {1: (0, 5), 10: (1, 7), 11: (10, 3), 20: (1, 100)}
    assert tree_ticks(table, 10) == 10
    assert tree_ticks(table, 1) == 115
    assert tree_ticks(table, 99) == 0


def _varint(v):
    out = bytearray()
    while True:
        b = v & 0x7f
        v >>= 7
        out.append(b | (0x80 if v else 0))
        if not v:
            return bytes(out)


def _bytes(field, data):
    return _varint(field << 3 | 2) + _varint(len(data)) + data


def _double(field, value):
    import struct
    return _varint(field << 3 | 1) + struct.pack('<d', value)


def test_hailo_monitor():
    from rainbow_web.system import hailo_monitor
    # As HailoRT 4.20 writes it (field layout read from a real file on the robot)
    msg = (_bytes(1, b'701')
           + _bytes(2, _bytes(1, b'auto_group_0'))             # idle: no fps, no load
           + _bytes(2, _bytes(1, b'yolov8m') + _double(2, 14.98) + _double(3, 52.4))
           + _bytes(3, _bytes(1, b'yolov8m')
                    + _bytes(2, _bytes(1, b'yolov8m/input') + _varint(3 << 3) + _varint(4)))
           + _bytes(4, _bytes(1, b'0000:01:00.0') + _double(2, 73.39) + _bytes(3, b'HAILO8')))
    assert hailo_monitor(msg) == {'load': 73.4, 'models': [['auto_group_0', 0.0, 0.0],
                                                           ['yolov8m', 52.4, 15.0]]}


def test_executable():
    assert executable('/usr/bin/python3\0/ws/install/rainbow_drivers/lib/rainbow_drivers/eyes'
                      '\0--ros-args\0') == 'eyes'
    assert executable('/opt/ros/jazzy/lib/robot_localization/ekf_node\0--ros-args\0') == 'ekf_node'
    assert executable('') == ''


def test_process_label():
    assert process_label('/opt/ros/jazzy/lib/rclcpp_components/component_container_isolated'
                         '\0--ros-args\0-r\0__node:=nav2_container\0--params-file\0x') == \
        'nav2_container'
    assert process_label('/usr/bin/python3\0/ws/lib/rainbow_drivers/eyes\0--ros-args\0') == 'eyes'
    assert process_label('arecord\0-D\0plughw:1\0') == 'arecord'


def test_program_processes():
    # 1 rainbow_launch.sh -> 2 ros2 launch -> 3 voice node -> 4 arecord; 5 bash helper
    table = {1: (0, 0), 2: (1, 0), 3: (2, 0), 4: (3, 0), 5: (2, 0), 9: (0, 0)}
    cmdlines = {
        1: '/bin/bash\0/ws/scripts/rainbow_launch.sh\0voice.launch.py\0',
        2: '/usr/bin/python3\0/opt/ros/jazzy/bin/ros2\0launch\0rainbow_bringup\0',
        3: '/usr/bin/python3\0/ws/lib/rainbow_voice/voice\0--ros-args\0-r\0__node:=voice\0',
        4: 'arecord\0-D\0plughw:1\0',
        5: '/bin/bash\0-c\0sleep 1\0',
    }
    assert program_processes(table, 1, cmdlines) == [('arecord', 4), ('voice', 3)]
    assert program_processes(table, 9, {}) == []
