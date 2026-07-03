#include <ros/ros.h>
#include "ros/param.h"
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <std_msgs/Float32MultiArray.h>
#include <std_msgs/Bool.h>
#include "failsafe.h"
#include <cstdio>
#include <unistd.h>
#include <termios.h>
#include <fcntl.h>
#include "getch.h"
#include <cmath>
#include <tf/tf.h>
#include <geometry_msgs/Point.h>
#include <queue>
#include <algorithm>

#define gravity 9.806
using namespace std;

bool init = false;
bool start = false;
//set control P-gain
double KPx=1, KPy=1, KPz=1.2;
//float KPx=5, KPy=5, KPz=1.2;
double KPyaw = 1;
double roll = 0, pitch = 0, yaw = 0;


class MAV
{
private:
    geometry_msgs::PoseStamped MAV_pose;
    ros::Subscriber pose_sub;
    queue<geometry_msgs::PoseStamped> pose_queue;
    int id;

public:
    MAV(ros::NodeHandle nh, string subTopic, int ID);
    void pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg);
    geometry_msgs::PoseStamped getPose();
    static int UAV_ID;
    static int delay_step;
};

int MAV::UAV_ID = 0;
int MAV::delay_step = 0;

MAV::MAV(ros::NodeHandle nh, string subTopic, int ID)
{
    pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(subTopic, 10, &MAV::pose_cb, this);
    id = ID;
}

void MAV::pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    if(id != UAV_ID)
    {
	pose_queue.push(*msg);
	if(pose_queue.size() >= delay_step)
	{
	    MAV_pose = pose_queue.front();
	    pose_queue = queue<geometry_msgs::PoseStamped>();
	}
    }
    else
	MAV_pose = *msg;
}

geometry_msgs::PoseStamped MAV::getPose(){return MAV_pose;}



void laplacian_remap(XmlRpc::XmlRpcValue laplacian_param, bool laplacian_map[][3])
{
    int k = 0;
    for(int i = 0; i < 3; i++)
    {
        for(int j = 0; j < 3; j++)
        {
	    ROS_ASSERT(laplacian_param[k].getType() == XmlRpc::XmlRpcValue::TypeInt);
            int a = laplacian_param[k];
	    laplacian_map[i][j] = a!=0;
	    k++;
        }
    }
}

// dynamic formation switching (spec 4.3): target offsets to interpolate towards
double old_vector_x[3] = {0, -1.0, -1.0};
double old_vector_y[3] = {0, -1.0,  1.0};
double target_vector_x[3] = {0, -1.0, -1.0};
double target_vector_y[3] = {0, -1.0,  1.0};
ros::Time interp_start_time;
const double INTERP_DURATION = 4.0;  // seconds, linear interpolation (spec 4.3)

void formation_cmd_cb(const std_msgs::Float32MultiArray::ConstPtr& msg)
{
    // msg->data = [dx1, dy1, dx2, dy2], offsets for follower index 1 and 2
    if(msg->data.size() != 4){
        ROS_WARN("formation_cmd expects 4 floats [dx1,dy1,dx2,dy2], got %zu", msg->data.size());
        return;
    }
    // capture whatever offset is currently in effect (may be mid-interpolation) as the new start point
    double alpha = min(1.0, (ros::Time::now() - interp_start_time).toSec() / INTERP_DURATION);
    for(int i = 1; i < 3; i++){
        old_vector_x[i] = old_vector_x[i] + alpha*(target_vector_x[i]-old_vector_x[i]);
        old_vector_y[i] = old_vector_y[i] + alpha*(target_vector_y[i]-old_vector_y[i]);
    }
    target_vector_x[1] = msg->data[0];
    target_vector_y[1] = msg->data[1];
    target_vector_x[2] = msg->data[2];
    target_vector_y[2] = msg->data[3];
    interp_start_time = ros::Time::now();
    ROS_INFO("formation_cmd received: target=[%.2f,%.2f,%.2f,%.2f], interpolating over %.1fs",
             target_vector_x[1], target_vector_y[1], target_vector_x[2], target_vector_y[2], INTERP_DURATION);
}

int main(int argc, char **argv)
{
    ros::init(argc, argv, "formation");
    ros::NodeHandle nh;

    ros::param::get("UAV_ID", MAV::UAV_ID);
    ros::param::get("delay_step", MAV::delay_step);

    //Subscriber
    MAV mav[3] = {MAV(nh, "/vrpn_client_node/LEADER/pose", 0),
                  MAV(nh, "/vrpn_client_node/MAV1/pose", 1),
                  MAV(nh, "/vrpn_client_node/MAV2/pose", 2)};

    ros::Subscriber formation_cmd_sub = nh.subscribe<std_msgs::Float32MultiArray>("/formation_cmd", 10, formation_cmd_cb);

    //Publisher
    ros::Publisher desired_vel_pub = nh.advertise<geometry_msgs::TwistStamped>("desired_velocity_raw", 100);

    // leader-staleness watchdog (spec 4.7): this MAV's own fail-safe trigger,
    // independent of velocity_cbf_generator so it still works even if that
    // process is down.
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    ros::Publisher leader_fresh_pub = nh.advertise<std_msgs::Bool>("leader_fresh", 1);
    bool leader_failsafe_latched = false;
    const ros::Duration LEADER_STALE_THRESHOLD(0.5);
    XmlRpc::XmlRpcValue laplacian_param;
    nh.getParam("laplacian", laplacian_param);
    ROS_ASSERT(laplacian_param.getType() == XmlRpc::XmlRpcValue::TypeArray);
    bool laplacian_map[3][3] = {0};
    laplacian_remap(laplacian_param, laplacian_map);

    // V-formation offsets from leader (spec 4.1), interpolated at runtime by formation_cmd_cb (spec 4.3)
    float leader_uav_vector_x[3];
    float leader_uav_vector_y[3];
    interp_start_time = ros::Time::now();

    float relative_map_x[3][3];
    float relative_map_y[3][3];

    // The setpoint publishing rate MUST be faster than 2Hz.
    ros::Rate rate(100);

    geometry_msgs::TwistStamped desired_vel;

    while (ros::ok()) {
        // leader-staleness watchdog (spec 4.7): trigger AUTO.LOITER once per
        // stale edge, not every loop -- resuming OFFBOARD is decided
        // elsewhere (velocity_cbf_generator), this only ever holds.
        bool leader_fresh = (ros::Time::now() - mav[0].getPose().header.stamp) < LEADER_STALE_THRESHOLD;
        std_msgs::Bool leader_fresh_msg;
        leader_fresh_msg.data = leader_fresh;
        leader_fresh_pub.publish(leader_fresh_msg);
        if(!leader_fresh && !leader_failsafe_latched){
            call_failsafe_hold(set_mode_client, "leader pose stale");
            leader_failsafe_latched = true;
        } else if(leader_fresh){
            leader_failsafe_latched = false;
        }

        // interpolate offsets towards the latest formation_cmd target (spec 4.3)
        double alpha = min(1.0, (ros::Time::now() - interp_start_time).toSec() / INTERP_DURATION);
        for(int i = 0; i < 3; i++){
            leader_uav_vector_x[i] = old_vector_x[i] + alpha*(target_vector_x[i]-old_vector_x[i]);
            leader_uav_vector_y[i] = old_vector_y[i] + alpha*(target_vector_y[i]-old_vector_y[i]);
        }
        for(int i = 0 ; i<3; i++){
            for(int j = 0 ; j<3 ; j++){
                relative_map_x[i][j] = leader_uav_vector_x[i] - leader_uav_vector_x[j];
                relative_map_y[i][j] = leader_uav_vector_y[i] - leader_uav_vector_y[j];
            }
        }

        desired_vel.twist.linear.x = 0;
        desired_vel.twist.linear.y = 0;
        desired_vel.twist.linear.z = 0;
        for(int i =0 ;i<3;i++){
            if(laplacian_map[MAV::UAV_ID][i] == 1){
                desired_vel.twist.linear.x += mav[i].getPose().pose.position.x - mav[MAV::UAV_ID].getPose().pose.position.x + relative_map_x[MAV::UAV_ID][i] ;
                desired_vel.twist.linear.y += mav[i].getPose().pose.position.y - mav[MAV::UAV_ID].getPose().pose.position.y + relative_map_y[MAV::UAV_ID][i] ;
                desired_vel.twist.linear.z += mav[i].getPose().pose.position.z - mav[MAV::UAV_ID].getPose().pose.position.z;
            }
        }
        desired_vel_pub.publish(desired_vel);

        ros::spinOnce();
        rate.sleep();
    }

    return 0;
}
