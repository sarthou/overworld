#!/usr/bin/env python3
"""Headless Overworld check: feed fake perceptions, read back the symbolic facts.

Publishes, through Overworld's fake perception modules (robot Eve at the map
origin, looking along +x):
  * table_1, an IKEA Lack low table (common_ground_ontology class LowTable,
    0.45 m high) 1.2 m in front of Eve,
  * mug_1 (class Mug) standing on the table,
  * mug_2 (class Mug) on the floor next to the table (negative control: the
    floor is static, so mug_2 must not be on top of anything),
  * the human Steve (head + base) standing behind the table, facing Eve,
then queries the robot's Ontologenius instance ("eve") for the facts that
Overworld's geometric reasoning wrote there. Exit code 0 when the expected
facts (and none of the wrong ones) are found.
"""

import json
import os
import sys

import rospy
from geometry_msgs.msg import PoseStamped
from ontologenius import OntologiesManipulator
from overworld.msg import AgentPose, EntitiesPoses, EntityPose

ROBOT = "eve"
TABLE_HEIGHT = 0.45  # ikea_low_table_lack.stl: origin on the table top, legs down to -0.45


def make_pose(name, x, y, z, quat=(0.0, 0.0, 0.0, 1.0)):
    msg = EntityPose()
    msg.id = name
    msg.pose = PoseStamped()
    msg.pose.header.frame_id = "map"
    msg.pose.pose.position.x = x
    msg.pose.pose.position.y = y
    msg.pose.pose.position.z = z
    (msg.pose.pose.orientation.x, msg.pose.pose.orientation.y,
     msg.pose.pose.orientation.z, msg.pose.pose.orientation.w) = quat
    return msg


def declare_types(onto, types):
    """Add the class of each new individual; re-send until Ontologenius has it
    (the feeder's stamped publisher may not be connected on the first tries)."""
    onto.feeder.waitConnected()
    for _ in range(20):
        for name, cls in types.items():
            onto.feeder.addInheritage(name, cls)
        onto.feeder.waitUpdate(1000)
        if all(cls in onto.individuals.getUp(name) for name, cls in types.items()):
            return True
        rospy.sleep(0.5)
    return False


def main():
    rx = float(os.environ.get("OWDS_ROBOT_X", "0.0"))
    ry = float(os.environ.get("OWDS_ROBOT_Y", "0.0"))
    duration = float(os.environ.get("OWDS_DEMO_SECONDS", "20"))
    out_dir = os.environ.get("OWDS_DEMO_OUT", "")

    rospy.init_node("overworld_demo_checker")
    obj_pub = rospy.Publisher("/overworld/fake_objects_poses", EntitiesPoses, queue_size=10)
    human_pub = rospy.Publisher("/overworld/fake_human_poses", AgentPose, queue_size=10)

    objects = EntitiesPoses()
    objects.entities = [
        make_pose("table_1", rx + 1.2, ry, TABLE_HEIGHT),
        make_pose("mug_1", rx + 1.2, ry + 0.1, TABLE_HEIGHT + 0.005),
        make_pose("mug_2", rx + 1.2, ry + 0.8, 0.0),
    ]
    human = AgentPose()
    human.id = "steve"
    human.parts = [
        # Sensor frames follow the camera (optical) convention, z forward:
        # this quaternion makes Steve look along -x, towards the table and Eve.
        make_pose("steve_head", rx + 2.5, ry + 0.3, 1.60, quat=(-0.5, -0.5, 0.5, 0.5)),
        make_pose("steve_base", rx + 2.5, ry + 0.3, 0.0, quat=(0.0, 0.0, 1.0, 0.0)),
    ]

    onto_manip = OntologiesManipulator()
    onto_manip.waitInit(5000)
    onto_manip.add(ROBOT)
    onto = onto_manip.get(ROBOT)
    # Overworld takes each object's mesh and classes (Support, Container,
    # Pickable) from the ontology, so the classes are declared before the
    # objects are first perceived.
    typed = declare_types(onto, {"table_1": "LowTable", "mug_1": "Mug", "mug_2": "Mug"})
    print("[demo] object classes declared in Ontologenius: %s" % typed)

    rate = rospy.Rate(10)
    end = rospy.Time.now() + rospy.Duration(duration)
    while not rospy.is_shutdown() and rospy.Time.now() < end:
        stamp = rospy.Time.now()
        for entity in objects.entities + human.parts:
            entity.pose.header.stamp = stamp
        obj_pub.publish(objects)
        human_pub.publish(human)
        rate.sleep()

    def get_on(subject, prop):
        return sorted(onto.individuals.getOn(subject, prop))

    facts = {}
    for subject in ["table_1", "mug_1", "mug_2", ROBOT, "eve_eye", "steve", "steve_eye"]:
        facts[subject] = {}
        for prop in ["isOnTopOf", "isInContainer", "isPerceiving", "isLookingAt"]:
            values = get_on(subject, prop)
            if values:
                facts[subject][prop] = values
                print("[demo] fact: %s %s %s" % (subject, prop, ", ".join(values)))

    checks = {
        "mug_1 isOnTopOf table_1": get_on("mug_1", "isOnTopOf") == ["table_1"],
        "table_1 on top of nothing": not get_on("table_1", "isOnTopOf"),
        "mug_2 on top of nothing": not get_on("mug_2", "isOnTopOf"),
        "eve_eye isPerceiving steve": "steve" in get_on("eve_eye", "isPerceiving"),
        "steve_eye isPerceiving eve": ROBOT in get_on("steve_eye", "isPerceiving"),
        # visibility from Steve's rendered (segmented) point of view
        "steve isLookingAt mug_1": "mug_1" in get_on("steve", "isLookingAt"),
    }
    for name, ok in checks.items():
        print("[demo] check %-30s %s" % (name, "ok" if ok else "FAILED"))

    if out_dir:
        with open(os.path.join(out_dir, "facts.json"), "w") as handle:
            json.dump({"facts": facts, "checks": checks}, handle, indent=2)

    return 0 if all(checks.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
