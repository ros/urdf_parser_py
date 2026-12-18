# urdf_parser_py

The `urdfdom_py` package provides the `urdf_parser_py` Python module,
which contains functions to parse a URDF model from a file or a string,
and Python classes mapping the URDF information to a Python structure.

The `display_urdf` script allows the user to display the parsing
result. It takes the path to a URDF file, or `-` to read the URDF from
standard input:

```shell
# Display a model from a file.
ros2 run urdfdom_py display_urdf /tmp/robot.urdf

# Also write the parsed model back out as URDF.
ros2 run urdfdom_py display_urdf /tmp/robot.urdf -o /tmp/out.urdf

# Display the model currently published by robot_state_publisher.
ros2 param get --hide-type /robot_state_publisher robot_description | ros2 run urdfdom_py display_urdf -
```

## Python API

```python
from urdf_parser_py.urdf import URDF

# Parse a string containing the robot description in URDF.
robot = URDF.from_xml_string("<robot name='myrobot'></robot>")

# Or load the model from a file.
robot = URDF.from_xml_file('/tmp/robot.urdf')

# Print the robot
print(robot)
```

Neither of these needs a running ROS graph. To get the model that the
rest of the system is using, subscribe to the `robot_description` topic
published by `robot_state_publisher` and parse the string it carries:

```python
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from urdf_parser_py.urdf import URDF


def callback(msg):
    robot = URDF.from_xml_string(msg.data)
    print(robot)


rclpy.init()
node = rclpy.create_node('urdf_listener')
# robot_description is published with transient local durability, so a
# matching subscription receives it even if it starts later.
qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
node.create_subscription(String, 'robot_description', callback, qos)
rclpy.spin(node)
```

`URDF` is an alias for the `Robot` class in `urdf_parser_py.urdf`. Once
you have a `robot` object, its `links` and `joints` lists (also
available by name through `link_map` and `joint_map`) hold the parsed
model, and helpers such as `get_root()` and `get_chain()` walk the
kinematic tree.

Parsing raises a `ParseError` if a required attribute or element is
missing. Unknown attributes and tags are only reported on standard
error, and parsing continues. To make those fatal as well, replace the
error hook:

```python
import urdf_parser_py.xml_reflection.core as xmlr_core


def raise_error(message):
    raise ValueError(message)


xmlr_core.on_error = raise_error
```

### Writing URDF

The same classes can be used to build a model, or modify a parsed one,
and write it out as URDF:

```python
from urdf_parser_py import urdf

robot = urdf.Robot('demo')
robot.add_link(urdf.Link('base'))
robot.add_link(urdf.Link('arm'))
robot.add_joint(urdf.Joint(
    'shoulder', parent='base', child='arm', joint_type='revolute',
    axis=[0, 0, 1],
    limit=urdf.JointLimit(effort=10, velocity=1, lower=-1.57, upper=1.57)))

print(robot.to_xml_string())
# <?xml version="1.0"?>
# <robot name="demo" version="1.0">
#   <link name="base"/>
#   <link name="arm"/>
#   <joint name="shoulder" type="revolute">
#     <axis xyz="0 0 1"/>
#     <parent link="base"/>
#     <child link="arm"/>
#     <limit effort="10" lower="-1.57" upper="1.57" velocity="1"/>
#   </joint>
# </robot>
```

## Development Setup

This is an `ament_python` package. From the root of a ROS 2 workspace
that contains this repository:

```shell
colcon build --packages-select urdfdom_py
colcon test --packages-select urdfdom_py
```

## Reflection

The URDF classes contain almost no hand-written XML parsing code.
Instead, each one is a plain Python class deriving from
`urdf_parser_py.xml_reflection.Object`, with a declarative description
of its XML attached by `reflect()`. That description is a list of:

* `Attribute(name, type)` - an XML attribute.
* `Element(name, type)` - a child element that appears at most once.
* `AggregateElement(name, type)` - a child element that may repeat. The
  values are collected, in document order, in a list attribute called
  `<name>s` by default.

The type can be `str`, `float`, a fixed-length vector of floats such as
`'vector3'`, or another reflected class. An `Attribute` or `Element` is
required unless `required=False` is passed.

From that description the base class provides `from_xml_string()`,
`from_xml_file()`, `to_xml_string()`, and the YAML dump used by
`print()`. A class can override `check_valid()` to add its own
validation.

For example:

```python
import urdf_parser_py.xml_reflection as xmlr


class Wheel(xmlr.Object):
    def __init__(self, name=None, radius=None, offset=None):
        self.name = name
        self.radius = radius
        self.offset = offset


xmlr.reflect(Wheel, tag='wheel', params=[
    xmlr.Attribute('name', str),
    xmlr.Attribute('radius', float),
    xmlr.Element('offset', 'vector3', required=False),
])


class Axle(xmlr.Object):
    def __init__(self, name=None):
        self.aggregate_init()
        self.name = name
        self.wheels = []


xmlr.reflect(Axle, tag='axle', params=[
    xmlr.Attribute('name', str),
    xmlr.AggregateElement('wheel', Wheel),
])

axle = Axle.from_xml_string("""
<axle name="front">
  <wheel name="left" radius="0.3"/>
  <wheel name="right" radius="0.3"><offset>0 0.5 0</offset></wheel>
</axle>""")

print(axle.wheels[1].offset)  # [0.0, 0.5, 0.0]

axle.add_aggregate('wheel', Wheel('spare', 0.25))
print(axle.to_xml_string())
```

`urdf_parser_py/urdf.py` is written entirely in this style, and is the
best reference for the remaining features.
