"""Writes Webots world files: the rover, the room and everything in it."""

import math

from rover_sim.geometry import Circle

WALL_HEIGHT = 0.4
OBSTACLE_HEIGHT = 0.3
WHEEL_RADIUS = 0.0325
WHEEL_SEPARATION = 0.18
WHEEL_WIDTH = 0.026
LIDAR_HEIGHT = 0.16
LIDAR_BEAMS = 500
LIDAR_MIN_RANGE = 0.05
LIDAR_MAX_RANGE = 12.0


def _paint(colour, shine=0.1):
    red, green, blue = colour
    return (f'appearance PBRAppearance {{ baseColor {red} {green} {blue} '
            f'roughness {1 - shine} metalness 0 }}')


def _box(length, width, height):
    return f'Box {{ size {length:.4f} {width:.4f} {height:.4f} }}'


def _cylinder(radius, height, detail=32):
    return f'Cylinder {{ radius {radius:.4f} height {height:.4f} subdivision {detail} }}'


def obstacle(shape, name, height, colour, define=''):
    """A solid thing standing on the floor."""
    if isinstance(shape, Circle):
        body, angle = _cylinder(shape.radius, height), 0.0
    else:
        body, angle = _box(shape.length, shape.width, height), shape.angle
    return (f'{define} Solid {{ translation {shape.x:.4f} {shape.y:.4f} {height / 2:.4f} '
            f'rotation 0 0 1 {angle:.5f} name "{name}" '
            f'children [ Shape {{ {_paint(colour)} geometry {body} }} ] '
            f'boundingObject {body} }}')


def course_nodes(course):
    """Everything that changes between courses, as one group."""
    parts = []
    for index, box in enumerate(course.boxes):
        is_wall = min(box.length, box.width) == 0.1 and box.angle == 0
        colour = (0.82, 0.82, 0.80) if is_wall else (0.55, 0.40, 0.28)
        parts.append(obstacle(box, f'box {index}', WALL_HEIGHT if is_wall else OBSTACLE_HEIGHT, colour))
    for index, circle in enumerate(course.circles):
        parts.append(obstacle(circle, f'cylinder {index}', OBSTACLE_HEIGHT, (0.30, 0.45, 0.60)))
    for index, mover in enumerate(course.movers):
        parts.append(obstacle(mover.at(0), f'mover {index}', OBSTACLE_HEIGHT, (0.85, 0.35, 0.15),
                              define=f'DEF MOVER_{index}'))
    goal_x, goal_y = course.goal
    parts.append(f'Pose {{ translation {goal_x:.4f} {goal_y:.4f} 0.002 children [ Shape {{ '
                 f'{_paint((0.1, 0.65, 0.25))} geometry {_cylinder(0.2, 0.002)} }} ] }}')
    return 'Group { children [ ' + '\n'.join(parts) + ' ] }'


def _wheel(side, y):
    return f'''
    HingeJoint {{
      jointParameters HingeJointParameters {{ axis 0 1 0 anchor 0 {y} {WHEEL_RADIUS} }}
      device [
        RotationalMotor {{ name "{side} motor" maxVelocity 15 acceleration 40 maxTorque 0.6 }}
        PositionSensor {{ name "{side} encoder" resolution 0.0028 }}
      ]
      endPoint Solid {{
        translation 0 {y} {WHEEL_RADIUS}
        rotation 1 0 0 1.5707963
        name "{side} wheel"
        contactMaterial "wheel"
        children [ Shape {{ {_paint((0.08, 0.08, 0.08))} geometry DEF {side.upper()}_WHEEL {_cylinder(WHEEL_RADIUS, WHEEL_WIDTH)} }} ]
        boundingObject USE {side.upper()}_WHEEL
        physics Physics {{ density -1 mass 0.05 }}
      }}
    }}'''


def rover_node(x, y, heading):
    """A 25 cm rover: two driven wheels, a rear caster and a lidar on top."""
    caster = 0.015
    return f'''
DEF ROVER Robot {{
  translation {x:.4f} {y:.4f} 0.0005
  rotation 0 0 1 {heading:.5f}
  name "rover"
  controller "<extern>"
  supervisor TRUE
  contactMaterial "caster"
  children [
    {_wheel('left', WHEEL_SEPARATION / 2)}
    {_wheel('right', -WHEEL_SEPARATION / 2)}
    Pose {{ translation 0 0 0.065 children [ Shape {{ {_paint((0.10, 0.35, 0.70), 0.4)} geometry DEF CHASSIS {_box(0.25, 0.145, 0.05)} }} ] }}
    Pose {{ translation 0.118 0 0.095 children [ Shape {{ {_paint((0.95, 0.75, 0.10))} geometry {_box(0.014, 0.09, 0.012)} }} ] }}
    Pose {{ translation 0 0 0.11 children [ Shape {{ {_paint((0.2, 0.2, 0.2))} geometry {_box(0.10, 0.08, 0.04)} }} ] }}
    Pose {{ translation -0.1 0 {caster} children [ Shape {{ {_paint((0.5, 0.5, 0.5))} geometry DEF CASTER Sphere {{ radius {caster} }} }} ] }}
    Lidar {{
      translation 0 0 {LIDAR_HEIGHT}
      name "lidar"
      children [ Shape {{ {_paint((0.05, 0.05, 0.05), 0.5)} geometry {_cylinder(0.028, 0.03)} }} ]
      numberOfLayers 1
      horizontalResolution {LIDAR_BEAMS}
      fieldOfView {2 * math.pi:.6f}
      minRange {LIDAR_MIN_RANGE}
      maxRange {LIDAR_MAX_RANGE}
    }}
    Gyro {{ name "gyro" }}
  ]
  boundingObject Group {{ children [
    Pose {{ translation 0 0 0.065 children [ USE CHASSIS ] }}
    Pose {{ translation -0.1 0 {caster} children [ USE CASTER ] }}
  ] }}
  physics Physics {{ density -1 mass 1.1 centerOfMass [ -0.035 0 0.04 ] }}
}}'''


def world_file(course, angled=False):
    x, y, heading = course.start
    middle_x, middle_y = course.width / 2, course.depth / 2
    height = 1.35 * max(course.width, course.depth * 1.3)
    view = (f'orientation -0.5773 0.5773 0.5773 2.0944\n  '
            f'position {middle_x:.3f} {middle_y:.3f} {height:.3f}')
    if angled:  # from above one side, which looks better on film
        view = (f'orientation -0.3361 0.3361 0.8798 1.6985\n  '
                f'position {middle_x:.3f} {middle_y - 0.95 * height:.3f} {0.85 * height:.3f}')
    return f'''#VRML_SIM R2025a utf8
WorldInfo {{
  title "Autonomous rover"
  basicTimeStep 20
  contactProperties [
    ContactProperties {{ material1 "wheel" coulombFriction 0.9 bounce 0 }}
    ContactProperties {{ material1 "caster" coulombFriction 0 bounce 0 }}
  ]
}}
DEF VIEW Viewpoint {{
  {view}
}}
Background {{ skyColor [ 0.75 0.82 0.90 ] luminosity 0.9 }}
DirectionalLight {{ ambientIntensity 0.6 direction 0.4 0.3 -1 intensity 1.6 castShadows FALSE }}
Solid {{
  translation 4 3.5 -0.05
  name "floor"
  children [ Shape {{ {_paint((0.93, 0.92, 0.89))} geometry DEF FLOOR Box {{ size 14 14 0.1 }} }} ]
  boundingObject USE FLOOR
}}
DEF COURSE Group {{ children [ {course_nodes(course)} ] }}
{rover_node(x, y, heading)}
'''
