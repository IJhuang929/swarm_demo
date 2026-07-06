#include <ros/ros.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/Twist.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <std_msgs/Int32.h>
#include <std_msgs/Bool.h>
#include "failsafe.h"
#include "getch.h"
#include <cmath>
#include <tf/tf.h>
#include <geometry_msgs/Point.h>
#include "OsqpEigen/OsqpEigen.h"
#include <Eigen/Dense>
#include <queue>
#define gravity 9.806

using namespace std;

bool desired_input_init = false;
bool pose_init = false;

//set control P-gain
double KPx=1, KPy=1, KPz=1.2;
double KPyaw = 1;

double roll = 0, pitch = 0, yaw = 0;

// var for desired_pose
geometry_msgs::PoseStamped desired_pose;
double desired_yaw = 0;
int kill_all_drone = 0;
int start_all_drone = 0;
// var for desired_velocity
geometry_msgs::TwistStamped desired_vel_raw;
geometry_msgs::TwistStamped desired_vel;        //output

// last CBF-filtered (or unconstrained-when-no-neighbor) velocity known to
// respect MAV_safe_D/obs_safe_D -- held onto briefly when velocity_cbf()'s
// QP solve fails (osqp-eigen constructs a fresh cold-start solver every
// call, see velocity_cbf() below, so occasional non-convergence right at a
// binding constraint boundary is expected), so a solver hiccup never lets
// an unclamped desired_vel_raw through while a neighbor is within the
// safety envelope.
geometry_msgs::TwistStamped last_safe_vel;
bool have_last_safe_vel = false;
int cbf_consecutive_fail_count = 0;
const int CBF_MAX_CONSECUTIVE_FAIL = 5;  // ~50ms at this loop's 100Hz rate

// speed limit for the velocity-formation path (spec 4.2): formation_node's
// raw error-derived velocity has no cap before this, unlike the
// position-mode follow() below, so it must be clamped here before the CBF.
double vel_limit_xy = 0.6;
double vel_limit_z = 0.4;

void clamp(double* v, double limit){
    if(*v <= -limit || *v >= limit){
        *v = limit * (*v)/abs(*v);
    }
}

// var for obstacle
//sgeometry_msgs::PoseStamped obstacle_pose;
mavros_msgs::State current_state;
geometry_msgs::PoseStamped host_mocap;
geometry_msgs::PoseStamped initial_pose;

class CBF_object
{
private:
    geometry_msgs::PoseStamped pose;
    ros::Subscriber pose_sub;
    bool exist;
    float safeDistance;
    float gamma;
    int id;
    queue<geometry_msgs::PoseStamped> pose_queue;
public:
    CBF_object(ros::NodeHandle nh, string subTopic, float safe_D, float gm, int ID);
    CBF_object(ros::NodeHandle nh, string subTopic);
    void pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg);
    geometry_msgs::PoseStamped getPose();
    bool getExist();
    float getSafeDistance();
    float getGamma();

    static int self_id;
    static int delay_step;
};

int CBF_object::self_id = 0;
int CBF_object::delay_step = 0;

CBF_object::CBF_object(ros::NodeHandle nh, string subTopic, float safe_D, float gm, int ID)
{
    pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(subTopic, 10, &CBF_object::pose_cb, this);
    exist = false;
    safeDistance = safe_D;
    gamma = gm;
    id = ID;
}
CBF_object::CBF_object(ros::NodeHandle nh, string subTopic)
{
    pose_sub = nh.subscribe<geometry_msgs::PoseStamped>(subTopic, 10, &CBF_object::pose_cb, this);
    exist = false;
}

void CBF_object::pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg)
{
    exist = true;
    if(id != self_id)
    {
	pose_queue.push(*msg);
	if(pose_queue.size() >= delay_step)
	{	
	    pose = pose_queue.front();
	    pose_queue = queue<geometry_msgs::PoseStamped>();
	}
    }
    else
	pose = *msg;
}

geometry_msgs::PoseStamped CBF_object::getPose(){return pose;}

bool CBF_object::getExist(){return exist;}

float CBF_object::getSafeDistance(){return safeDistance;}

float CBF_object::getGamma(){return gamma;}

// Whether any neighbor (obstacle or other MAV) has fresh pose data, i.e.
// there's actually something for velocity_cbf() to avoid. This used to only
// check cbO[0] (the obstacle), which meant CBF avoidance between MAVs never
// ran unless an obstacle rigid body was also being streamed from Motive.
bool any_neighbor_fresh(CBF_object cbO[], int self_id){
    for(int i = 0; i < 5; i++){
        if(i != self_id && cbO[i].getExist() &&
           (ros::Time::now() - cbO[i].getPose().header.stamp) < POSE_STALE_THRESHOLD){
            return true;
        }
    }
    return false;
}

void bound_yaw(double* yaw){
        if(*yaw>M_PI)
            *yaw = *yaw - 2*M_PI;
        else if(*yaw<-M_PI)
            *yaw = *yaw + 2*M_PI;
}

void state_cb(const mavros_msgs::State::ConstPtr& msg) {
    current_state = *msg;
}

void host_pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg){
    //store odometry into global variable
    if(pose_init == false){
        pose_init = true;
    }
    host_mocap = *msg;

    //transfer quartenion to roll, pitch, yaw
    tf::Quaternion Q(
        host_mocap.pose.orientation.x,
        host_mocap.pose.orientation.y,
        host_mocap.pose.orientation.z,
        host_mocap.pose.orientation.w);
    tf::Matrix3x3(Q).getRPY(roll,pitch,yaw);
}

void desired_pose_cb(const geometry_msgs::PoseStamped::ConstPtr& msg){
    //store odometry into global variable
    desired_pose = *msg;
    
    if(desired_input_init == false){
        desired_input_init = true;
    }
    tf::Quaternion Q(
    msg->pose.orientation.x,
    msg->pose.orientation.y,
    msg->pose.orientation.z,
    msg->pose.orientation.w);
    desired_yaw = tf::getYaw(Q);
    bound_yaw(&desired_yaw);
}

void desired_vel_cb(const geometry_msgs::TwistStamped::ConstPtr& msg){
    //store odometry into global variable
    desired_vel_raw = *msg;

    //speed limit (spec 4.2), applied before this goes into velocity_cbf()
    clamp(&desired_vel_raw.twist.linear.x, vel_limit_xy);
    clamp(&desired_vel_raw.twist.linear.y, vel_limit_xy);
    clamp(&desired_vel_raw.twist.linear.z, vel_limit_z);

    if(desired_input_init == false){
        desired_input_init = true;
    }
}

void follow(geometry_msgs::PoseStamped desired_pose,double desired_yaw, geometry_msgs::TwistStamped *desired_vel, geometry_msgs::PoseStamped uav_pose)
{
    double err_x, err_y, err_z, err_yaw;
    double ux,uy,uz,uyaw;
    //compute error: desired - measurement
    err_x = desired_pose.pose.position.x - uav_pose.pose.position.x;
    err_y = desired_pose.pose.position.y - uav_pose.pose.position.y;
    err_z = desired_pose.pose.position.z - uav_pose.pose.position.z;
    err_yaw = desired_yaw - yaw;

    bound_yaw( &err_yaw );

    //ROS_INFO("err: %.3f,%.3f,%.3f,%.3f", err_x, err_y, err_z, err_yaw/M_PI*180);

    ux = KPx*err_x;
    uy = KPy*err_y;
    uz = KPz*err_z;
    uyaw = KPyaw*err_yaw;

    //set max&min for control input
    /*
    if(ux<=-1.5 ||ux>=1.5)
    {
      ux = 1.5*ux/abs(ux);
    }
    if(uy<=-1.5 ||uy>=1.5)
    {
      uy = 1.5*uy/abs(uy);
    }
    */
    if(uz<=-0.4 ||uz>=0.4)
    {
      uz = 0.4*uz/abs(uz);
    }
    //output control input
    desired_vel->twist.linear.x = ux;
    desired_vel->twist.linear.y = uy;
    desired_vel->twist.linear.z = uz;
    desired_vel->twist.angular.z = uyaw;
}

void follow_yaw(geometry_msgs::TwistStamped& desired_vel, double desired_yaw)
{
	double err_yaw, u_yaw;
	err_yaw = desired_yaw - yaw;
	bound_yaw( &err_yaw );
	u_yaw = KPyaw*err_yaw;
	desired_vel.twist.angular.z = u_yaw;
}

int velocity_cbf(geometry_msgs::TwistStamped desired_vel_raw,geometry_msgs::TwistStamped* desired_vel, CBF_object cbO[]){

            Eigen::SparseMatrix<double> hessian_Matrix;
            Eigen::VectorXd gradient;
            Eigen::SparseMatrix<double> linearMatrix;
            Eigen::VectorXd lowerBound;
            Eigen::VectorXd upperBound;

            hessian_Matrix.resize(2,2);
            hessian_Matrix.insert(0,0) = 1;
            hessian_Matrix.insert(1,0) = 0;
            hessian_Matrix.insert(0,1) = 0;
            hessian_Matrix.insert(1,1) = 1;

            gradient.resize(2);
            gradient << - desired_vel_raw.twist.linear.x , - desired_vel_raw.twist.linear.y;
	   
	    int cbf_num = 0;
	    for(int i = 0; i < 5; i++)
	    {
	        if(cbO[i].getExist() == true)
		      cbf_num++;
	    }
	   ////////////////////// cbf constraints ///////////////////////// 
            upperBound.resize(cbf_num-1);
            lowerBound.resize(cbf_num-1);
            linearMatrix.resize(cbf_num-1,2);
            int j = 0;
            for(int i = 0; i < 5; i++)
            {
                if(i != CBF_object::self_id && cbO[i].getExist() == true)
                {
                    linearMatrix.insert(j,0) = 2*(cbO[i].getPose().pose.position.x - host_mocap.pose.position.x );
                    linearMatrix.insert(j,1) = 2*(cbO[i].getPose().pose.position.y - host_mocap.pose.position.y );
            	    upperBound(j) = cbO[i].getGamma()*(pow((cbO[i].getPose().pose.position.x - host_mocap.pose.position.x ),2)+
           			 pow((cbO[i].getPose().pose.position.y - host_mocap.pose.position.y ),2)-
            			 pow(cbO[i].getSafeDistance(),2));
		    lowerBound(j) = -OsqpEigen::INFTY;

		    j++;
                }   
            }

            OsqpEigen::Solver solver;
            solver.settings()->setWarmStart(true);
            solver.settings()->setVerbosity(false);

            solver.data()->setNumberOfVariables(2);
            solver.data()->setNumberOfConstraints(cbf_num-1);

            if(!solver.data()->setHessianMatrix(hessian_Matrix)) return 1;
            if(!solver.data()->setGradient(gradient)) return 1;
            if(!solver.data()->setLinearConstraintsMatrix(linearMatrix)) return 1;
            if(!solver.data()->setLowerBound(lowerBound)) return 1;
            if(!solver.data()->setUpperBound(upperBound)) return 1;
            if(!solver.initSolver()) return 1;
            if(solver.solveProblem() != OsqpEigen::ErrorExitFlag::NoError) return 1;

            Eigen::VectorXd QPSolution;
            QPSolution = solver.getSolution();
            *desired_vel = desired_vel_raw;
            desired_vel->twist.linear.x = QPSolution(0);
            desired_vel->twist.linear.y = QPSolution(1);

            return 0;
}

void start_cb(const std_msgs::Int32 msg){
    //store odometry into global variable
    start_all_drone = msg.data;
}
void kill_cb(const std_msgs::Int32 msg){
    //store odometry into global variable
    kill_all_drone = msg.data;
}

// fail-safe state (spec 4.7): once any of self/neighbor/leader data goes
// stale, or the manual kill key is pressed, this MAV holds in AUTO.LOITER
// until an explicit /uav_resume request arrives AND every condition that
// applies to this launch config has been continuously healthy for
// RECOVERY_HOLD_DURATION. "ever_seen" flags mean a topic that never shows up
// in this launch config (e.g. no formation_node in position-mode bench
// tests) is simply excluded from the readiness check instead of blocking
// resume forever.
const ros::Duration RECOVERY_HOLD_DURATION(1.5);

bool in_failsafe = false;
bool kill_latched = false;
bool resume_latched = false;
bool land_latched = false;
int resume_all_drone = 0;
int land_all_drone = 0;

bool leader_fresh_received_ever = false;
bool leader_fresh_from_formation = false;
bool any_neighbor_ever_seen = false;

void resume_cb(const std_msgs::Int32 msg){
    resume_all_drone = msg.data;
}
void land_cb(const std_msgs::Int32 msg){
    land_all_drone = msg.data;
}
void leader_fresh_cb(const std_msgs::Bool::ConstPtr& msg){
    leader_fresh_received_ever = true;
    leader_fresh_from_formation = msg->data;
}
int main(int argc, char **argv)
{
    //  ROS_initialize  //
    ros::init(argc, argv, "velocity_cbf");
    ros::NodeHandle nh,private_nh("~");
    
    ros::param::get("UAV_ID", CBF_object::self_id);
    ros::param::get("delay_step", CBF_object::delay_step);
    ros::param::param("vel_limit_xy", vel_limit_xy, 0.6);
    ros::param::param("vel_limit_z", vel_limit_z, 0.4);

    string use_input_s;
    if(private_nh.getParam("use_input", use_input_s) == false) {
       ROS_FATAL("No use_input is assigned.");
       //exit(0);
       use_input_s = "position";
    }   
    std::cout<< use_input_s << "\n";
    string MAV_self_topic;
    ros::param::get("sub_topic", MAV_self_topic);
    //    subscriber    //
    ros::Subscriber state_sub = nh.subscribe<mavros_msgs::State>("mavros/state", 100, state_cb);
    ros::Subscriber host_sub = nh.subscribe<geometry_msgs::PoseStamped>(MAV_self_topic, 10, host_pose_cb);
    
    ros::Subscriber desired_pose_sub = nh.subscribe<geometry_msgs::PoseStamped>("desired_pose", 10, desired_pose_cb);
    ros::Subscriber desired_velocity_sub = nh.subscribe<geometry_msgs::TwistStamped>("desired_velocity_raw", 10, desired_vel_cb);
    
    ros::Subscriber uav_start_sub = nh.subscribe<std_msgs::Int32>("/uav_start", 10, start_cb);
    ros::Subscriber uav_killer_sub = nh.subscribe<std_msgs::Int32>("/uav_kill", 10, kill_cb);
    ros::Subscriber uav_resume_sub = nh.subscribe<std_msgs::Int32>("/uav_resume", 10, resume_cb);
    ros::Subscriber uav_land_sub = nh.subscribe<std_msgs::Int32>("/uav_land", 10, land_cb);
    ros::Subscriber leader_fresh_sub = nh.subscribe<std_msgs::Bool>("leader_fresh", 10, leader_fresh_cb);
    // publisher
    ros::Publisher local_vel_pub = nh.advertise<geometry_msgs::TwistStamped>("mavros/setpoint_velocity/cmd_vel", 2);
    // service
    ros::ServiceClient arming_client = nh.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
    ros::ServiceClient set_mode_client = nh.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
    ros::Rate rate(100);

    float obstacle_Gamma, obstacle_SafeDistance, MAV_Gamma, MAV_SafeDistance;
    ros::param::get("obs_gamma", obstacle_Gamma);
    ros::param::get("obs_safe_D", obstacle_SafeDistance);
    ros::param::get("MAV_gamma", MAV_Gamma);
    ros::param::get("MAV_safe_D", MAV_SafeDistance);


    CBF_object cbO[5] = {CBF_object(nh, "/vrpn_client_node/obstacle/pose",obstacle_SafeDistance, obstacle_Gamma, 0),
                         CBF_object(nh, "/vrpn_client_node/MAV1/pose", MAV_SafeDistance, MAV_Gamma, 1),
                         CBF_object(nh, "/vrpn_client_node/MAV2/pose", MAV_SafeDistance, MAV_Gamma, 2),
                         CBF_object(nh, "/vrpn_client_node/MAV3/pose", MAV_SafeDistance, MAV_Gamma, 3),
                         CBF_object(nh, "/vrpn_client_node/MAV4/pose", MAV_SafeDistance, MAV_Gamma, 4)};

    ROS_INFO("Wait for pose and desired input init");
    while (ros::ok() && (!desired_input_init || !pose_init)) {
        ros::spinOnce();
        rate.sleep();
        ROS_INFO("Wait for pose and desired input init %d,%d",desired_input_init,pose_init);
    }
    ROS_INFO("pose initialized");
    
    ROS_INFO("Wait for FCU connection");
    while (ros::ok() && !current_state.connected) {
        ros::spinOnce();
        rate.sleep();
        ROS_INFO("Wait for FCU");
    }
    ROS_INFO("FCU connected");

    ROS_INFO("Wait for UAV all start signal");
    while (ros::ok()) {
        if(start_all_drone == 1){
            break;
        }
        ros::spinOnce();
        rate.sleep();
        ROS_INFO("Wait for UAV all start signal");
    }
    ROS_INFO("get UAV all start signal");

    
    //send a few velocity setpoints before starting
    for(int i = 0; ros::ok() && i < 20; i++){
        local_vel_pub.publish(desired_vel);
        rate.sleep();
    }
    
    mavros_msgs::SetMode offb_set_mode;
    offb_set_mode.request.custom_mode = "OFFBOARD";

    mavros_msgs::CommandBool arm_cmd;
    arm_cmd.request.value = true;
    ros::Time last_request = ros::Time::now();

    ros::Time last_self_stale = ros::Time::now();
    ros::Time last_neighbor_stale = ros::Time::now();
    ros::Time last_leader_stale = ros::Time::now();

    if( set_mode_client.call(offb_set_mode) && offb_set_mode.response.mode_sent) {
        ROS_INFO("Offboard enabled");
    }

    if( arming_client.call(arm_cmd) && arm_cmd.response.success) {
        ROS_INFO("Vehicle armed");
    }
    while (ros::ok()) {
        // fail-safe watchdogs (spec 4.7): self mocap, CBF neighbors, and (if
        // formation_node is part of this launch) the leader link.
        bool self_fresh = (ros::Time::now() - host_mocap.header.stamp) < POSE_STALE_THRESHOLD;
        bool neighbor_fresh = any_neighbor_fresh(cbO, CBF_object::self_id);
        if(neighbor_fresh) any_neighbor_ever_seen = true;

        if(!self_fresh) last_self_stale = ros::Time::now();
        if(any_neighbor_ever_seen && !neighbor_fresh) last_neighbor_stale = ros::Time::now();
        if(leader_fresh_received_ever && !leader_fresh_from_formation) last_leader_stale = ros::Time::now();

        bool self_ok = (ros::Time::now() - last_self_stale) >= RECOVERY_HOLD_DURATION;
        bool neighbor_ok = !any_neighbor_ever_seen || (ros::Time::now() - last_neighbor_stale) >= RECOVERY_HOLD_DURATION;
        bool leader_ok = !leader_fresh_received_ever || (ros::Time::now() - last_leader_stale) >= RECOVERY_HOLD_DURATION;
        bool ready_to_resume = self_ok && neighbor_ok && leader_ok;

        if(!self_fresh && !in_failsafe){
            call_failsafe_hold(set_mode_client, "self pose stale");
            in_failsafe = true;
        }
        if(any_neighbor_ever_seen && !neighbor_fresh && !in_failsafe){
            call_failsafe_hold(set_mode_client, "neighbor pose stale");
            in_failsafe = true;
        }
        if(leader_fresh_received_ever && !leader_fresh_from_formation && !in_failsafe){
            call_failsafe_hold(set_mode_client, "leader pose stale (reported by formation_node)");
            in_failsafe = true;
        }

        //keyboard control: manual kill (edge-triggered, no more disarm+STABILIZED)
        if(kill_all_drone == 1 && !kill_latched){
            call_failsafe_hold(set_mode_client, "manual /uav_kill");
            in_failsafe = true;
            kill_latched = true;
        } else if(kill_all_drone == 0){
            kill_latched = false;
        }

        // manual land (edge-triggered): hands off to PX4's native AUTO.LAND.
        // CBF avoidance no longer applies once out of OFFBOARD -- operator is
        // responsible for triggering this only with safe formation spacing.
        // Suspends OFFBOARD/arm maintenance below the same way manual kill
        // does; pressing 'g' afterwards re-engages OFFBOARD (abort landing).
        if(land_all_drone == 1 && !land_latched){
            call_auto_land(set_mode_client, "manual /uav_land");
            in_failsafe = true;
            land_latched = true;
        } else if(land_all_drone == 0){
            land_latched = false;
        }

        // manual resume (edge-triggered): only actually clears fail-safe if
        // every condition that applies has been healthy for
        // RECOVERY_HOLD_DURATION; never auto-resumes on its own.
        if(resume_all_drone == 1 && !resume_latched){
            resume_latched = true;
            if(in_failsafe && ready_to_resume){
                ROS_WARN("resume: leaving fail-safe hold, re-enabling OFFBOARD");
                in_failsafe = false;
                kill_all_drone = 0;
            } else if(in_failsafe){
                ROS_WARN("resume requested but not ready: self_ok=%d neighbor_ok=%d leader_ok=%d",
                          self_ok, neighbor_ok, leader_ok);
            }
        } else if(resume_all_drone == 0){
            resume_latched = false;
        }

        if(in_failsafe && ready_to_resume){
            ROS_INFO_THROTTLE(2.0, "data recovered - press 'g' to resume OFFBOARD");
        }

        // OFFBOARD/arm maintenance is suspended while holding in fail-safe,
        // so it doesn't fight AUTO.LOITER; desired_vel is still computed and
        // published unconditionally below so the setpoint stream never stops
        // (PX4 refuses OFFBOARD entry without a continuous recent stream).
        if(!in_failsafe){
            if (current_state.mode != "OFFBOARD" &&
                    (ros::Time::now() - last_request > ros::Duration(2.0))) {
                if( set_mode_client.call(offb_set_mode) &&
                        offb_set_mode.response.mode_sent) {
                    ROS_INFO("Offboard enabled");
                }
                last_request = ros::Time::now();
            } else {

                if (!current_state.armed &&
                        (ros::Time::now() - last_request > ros::Duration(2.0))) {
                    if( arming_client.call(arm_cmd) &&
                            arm_cmd.response.success) {
                        ROS_INFO("Vehicle armed");
                    }
                    last_request = ros::Time::now();
                }
            }
        }
        //ROS_INFO("setpoint: %.2f, %.2f, %.2f, %.2f", desired_pose.pose.position.x, desired_pose.pose.position.y, desired_pose.pose.position.z, desired_yaw/M_PI*180);
        //follow desired_pose
        if(use_input_s == "position"){
            follow(desired_pose,desired_yaw, &desired_vel_raw, host_mocap);
        }
        
        //avoid collicsion
        //ROS_INFO("origin input:vx: %f vy: %f \n",desired_vel.twist.linear.x,desired_vel.twist.linear.y); 
         
        //run CBF whenever any neighbor (obstacle or other MAV) has fresh pose data
        if(neighbor_fresh){
            if(velocity_cbf( desired_vel_raw , &desired_vel, cbO)!=0){
                // QP solve failed -- do NOT fall through to the unclamped
                // desired_vel_raw while a neighbor is within the safety
                // envelope. Hold the last known-safe velocity for a few
                // ticks (transient solver hiccup); if it keeps failing,
                // stop trusting a possibly-stale hold and go to fail-safe
                // instead, same as the staleness-triggered paths above.
                cbf_consecutive_fail_count++;
                if(have_last_safe_vel && cbf_consecutive_fail_count <= CBF_MAX_CONSECUTIVE_FAIL){
                    ROS_WARN_THROTTLE(1.0, "CBF QP solve failed, holding last known safe velocity (%d consecutive)", cbf_consecutive_fail_count);
                    desired_vel = last_safe_vel;
                } else {
                    ROS_WARN("CBF QP solve failed repeatedly (%d consecutive) with no safe velocity to hold -- fail-safe instead of an unclamped velocity near a neighbor", cbf_consecutive_fail_count);
                    call_failsafe_hold(set_mode_client, "CBF solve failure");
                    in_failsafe = true;
                    desired_vel = last_safe_vel;  // defaults to zero twist if have_last_safe_vel was never true
                }
            } else {
                cbf_consecutive_fail_count = 0;
                last_safe_vel = desired_vel;
                have_last_safe_vel = true;
            }
            //  ROS_INFO("cbf input:vx: %f vy: %f \n",desired_vel.twist.linear.x,desired_vel.twist.linear.y);

        }
        else{
            desired_vel = desired_vel_raw;
            // no neighbor to avoid right now, so the raw velocity IS safe --
            // keep it fresh as the fallback for the moment a neighbor first
            // appears (rather than only ever having a safe value once the
            // first successful CBF solve happens).
            cbf_consecutive_fail_count = 0;
            last_safe_vel = desired_vel;
            have_last_safe_vel = true;
        }
        
        follow_yaw(desired_vel, M_PI/2);
        local_vel_pub.publish(desired_vel);

        ros::spinOnce();
        rate.sleep();
    }
    return 0;
}



