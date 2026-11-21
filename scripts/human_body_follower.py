#!/usr/bin/env python3
"""Keep the person's invisible collision cylinder (model 'human_body') where
the animated actor ('human') is, so lidars and contact sensors see the person.

The pose is computed from the trajectory in /corridor/human (the same numbers
make_corridor.py wrote into the actor's script) and the sim clock, not copied
from the actor's reported pose: that pose is briefly wrong after a
reset_simulation, and a body teleported onto the robot throws it away.
The cylinder is moved with /gazebo/set_model_state (topic) at `rate` Hz.
"""
import rospy
from gazebo_msgs.msg import ModelState


def scripted_x(h, t):
    """Person's x at sim time t, as in the actor's waypoints."""
    x0 = float(h["x"])
    if h["mode"] != "walking":
        return x0
    delay, speed, end_x = float(h["delay"]), float(h["speed"]), float(h["end_x"])
    if t <= delay or end_x <= x0:
        return x0
    return min(x0 + speed * (t - delay), end_x)


def main():
    rospy.init_node("human_body_follower")
    h = rospy.get_param("/corridor/human", {"mode": "none"})
    if h.get("mode", "none") == "none":
        rospy.loginfo("human_body_follower: no person in this world")
        rospy.spin()
        return
    rate = float(rospy.get_param("~rate", 50.0))
    pub = rospy.Publisher("/gazebo/set_model_state", ModelState, queue_size=1)
    s = ModelState()
    s.model_name = "human_body"
    s.reference_frame = "world"
    s.pose.position.y = float(h["y"])
    s.pose.position.z = float(h.get("height", 1.7)) / 2
    s.pose.orientation.w = 1.0
    r = rospy.Rate(rate)
    while not rospy.is_shutdown():
        s.pose.position.x = scripted_x(h, rospy.get_time())
        pub.publish(s)
        try:
            r.sleep()
        except rospy.ROSTimeMovedBackwardsException:
            r = rospy.Rate(rate)          # reset_simulation
        except rospy.ROSInterruptException:
            break


if __name__ == "__main__":
    main()
