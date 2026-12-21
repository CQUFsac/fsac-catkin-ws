#include <ros/ros.h>
#include <racing_loc_mod/VehicleState.h>

class FakeLocalizationNode
{
public:
    FakeLocalizationNode()
    {
        pub_ = nh_.advertise<racing_loc_mod::VehicleState>("/localization/vehicle_state", 10);
        timer_ = nh_.createTimer(ros::Duration(0.02), &FakeLocalizationNode::timerCallback, this);  // 50 Hz

        // Parameters
        nh_.param<float>("fake/init_x", x_, 0.0f);
        nh_.param<float>("fake/init_y", y_, 0.0f);
        nh_.param<float>("fake/init_yaw", yaw_, 0.0f);
        nh_.param<float>("fake/init_speed", speed_, 1.0f);

        ROS_INFO("[FakeLocalizationNode] Initialized. Publishing at 50 Hz");
        ROS_INFO("[FakeLocalizationNode] x=%.2f, y=%.2f, yaw=%.2f, speed=%.2f", x_, y_, yaw_, speed_);
    }

private:
    void timerCallback(const ros::TimerEvent&)
    {
        racing_loc_mod::VehicleState msg;
        msg.header.stamp = ros::Time::now();
        msg.header.frame_id = "base_link";

        msg.x = x_;
        msg.y = y_;
        msg.yaw = yaw_;

        msg.vx = speed_;
        msg.vy = 0.0f;
        msg.speed = speed_;

        msg.yaw_rate = 0.0f;

        msg.ax = 0.0f;
        msg.ay = 0.0f;

        pub_.publish(msg);
    }

    ros::NodeHandle nh_;
    ros::Publisher pub_;
    ros::Timer timer_;

    float x_, y_, yaw_, speed_;
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "fake_localization_node");
    FakeLocalizationNode node;
    ros::spin();
    return 0;
}