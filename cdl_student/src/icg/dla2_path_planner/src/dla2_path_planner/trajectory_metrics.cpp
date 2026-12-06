
#include <ros/ros.h>
#include <mav_planning_msgs/PolynomialTrajectory4D.h>

#include <mav_trajectory_generation/trajectory.h>
#include <mav_trajectory_generation/motion_defines.h>
#include <mav_trajectory_generation_ros/ros_conversions.h>

#include <Eigen/Core>

#include <iostream>
#include <iomanip>
#include <vector>
#include <cmath>

class TrajectoryMetrics
{
public:
    TrajectoryMetrics()
    {
        subscriber_ = nh_.subscribe("/trajectory_generator/smooth_trajectory", 1, &TrajectoryMetrics::callback, this);
    }

private:
    ros::NodeHandle nh_;
    ros::Subscriber subscriber_;

    void callback(const mav_planning_msgs::PolynomialTrajectory4D::ConstPtr& msg)
    {
        mav_trajectory_generation::Trajectory trajectory;
        if (!mav_trajectory_generation::polynomialTrajectoryMsgToTrajectory(*msg, &trajectory))
        {
            ROS_ERROR("Could not convert trajectory message.");
            return;
        }

        double totalTime = trajectory.getMaxTime();
        double totalLength = 0.0;
        double dt = 0.01;
        int samples = std::ceil(totalTime / dt);

        Eigen::Vector3d previousPosition;
        bool firstPoint = true;

        for (int i = 0; i <= samples; ++i)
        {
            double t = totalTime * i / samples;
            Eigen::VectorXd position = trajectory.evaluate(t, mav_trajectory_generation::derivative_order::POSITION);
            Eigen::Vector3d currentPosition = position.head<3>();
            if (!firstPoint)
                totalLength += (currentPosition - previousPosition).norm();

            previousPosition = currentPosition;
            firstPoint = false;
        }

        std::vector<int> dimensions = {0, 1, 2};

        mav_trajectory_generation::Extremum minValue;
        mav_trajectory_generation::Extremum maxValue;


        bool success = true;
        double maxVelocity = 0.0;
        double maxAcceleration = 0.0;
        double maxJerk = 0.0;
        double maxSnap = 0.0;

        success &= trajectory.computeMinMaxMagnitude(mav_trajectory_generation::derivative_order::VELOCITY, dimensions, &minValue, &maxValue);
        maxVelocity = maxValue.value;

        success &= trajectory.computeMinMaxMagnitude(mav_trajectory_generation::derivative_order::ACCELERATION, dimensions, &minValue, &maxValue);
        maxAcceleration = maxValue.value;

        success &= trajectory.computeMinMaxMagnitude(mav_trajectory_generation::derivative_order::JERK, dimensions, &minValue, &maxValue);
        maxJerk = maxValue.value;

        success &= trajectory.computeMinMaxMagnitude(mav_trajectory_generation::derivative_order::SNAP, dimensions, &minValue, &maxValue);
        maxSnap = maxValue.value;

        if (!success)
            ROS_WARN("Could not calculate all derivatives");


        std::cout << "\n--- Smooth trajectory metrics ---\n";
        std::cout << std::fixed << std::setprecision(3);
        std::cout << "Traversal time:       " << totalTime << " s\n";
        std::cout << "Trajectory length:    " << totalLength << " m\n";
        std::cout << "Maximum velocity:     " << maxVelocity << " m/s\n";
        std::cout << "Maximum acceleration: " << maxAcceleration << " m/s^2\n";
        std::cout << "Maximum jerk:         " << maxJerk << " m/s^3\n";
        std::cout << "Maximum snap:         " << maxSnap << " m/s^4\n";
    }
};

int main(int argc, char** argv)
{
    ros::init(argc, argv, "trajectory_metrics");

    TrajectoryMetrics metrics;

    ros::spin();

    return 0;
}
