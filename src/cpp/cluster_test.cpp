
#include <iostream>
#include <vector>
#include <memory>
#include <string>
#include <functional>
#include <limits>
#include <algorithm>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <geometry_msgs/msg/polygon.hpp>
#include <geometry_msgs/msg/point32.hpp>

// Replace your_package with the package containing ObstacleLocations.msg
#include <your_package/msg/obstacle_locations.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <pcl_conversions/pcl_conversions.h>

#include <pcl/filters/extract_indices.h>
#include <pcl/filters/filter.h>

#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/segmentation/extract_clusters.h>

#include <pcl/search/kdtree.h>


class ObstacleDetection : public rclcpp::Node
{
public:

    using PointT = pcl::PointXYZ;
    using Cloud = pcl::PointCloud<PointT>;

    using ObstacleMsg = your_package::msg::ObstacleLocations;


    ObstacleDetection() : Node("obstacle_detection")
    {
        std::string topic = this->declare_parameter<std::string>(
            "cloud_topic",
            "/camera/depth/color/points"
        );

        publisher_ = this->create_publisher<ObstacleMsg>(
            "/obstacle_locations",
            10
        );

        subscription_ = this->create_subscription<
            sensor_msgs::msg::PointCloud2>(
                topic,
                10,
                std::bind(
                    &ObstacleDetection::cloudCallback,
                    this,
                    std::placeholders::_1
                )
            );

        RCLCPP_INFO(
            this->get_logger(),
            "Obstacle detection started"
        );

        RCLCPP_INFO(
            this->get_logger(),
            "Subscribing to: %s",
            topic.c_str()
        );
    }


private:

    void cloudCallback(
        const sensor_msgs::msg::PointCloud2::SharedPtr msg)
    {
        // ==========================================
        // STEP 1: Convert ROS PointCloud2 to PCL
        // ==========================================

        Cloud::Ptr cloud(new Cloud);

        pcl::fromROSMsg(*msg, *cloud);

        if (cloud->empty())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "Empty point cloud"
            );
            return;
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Input points: %zu",
            cloud->size()
        );


        // ==========================================
        // STEP 2: Remove invalid NaN points
        // ==========================================

        Cloud::Ptr finite_cloud(new Cloud);

        std::vector<int> valid_indices;

        pcl::removeNaNFromPointCloud(
            *cloud,
            *finite_cloud,
            valid_indices
        );

        cloud = finite_cloud;


        // ==========================================
        // STEP 3: Ground plane removal using RANSAC
        // ==========================================

        pcl::SACSegmentation<PointT> seg;

        pcl::PointIndices::Ptr ground_indices(
            new pcl::PointIndices
        );

        pcl::ModelCoefficients::Ptr coefficients(
            new pcl::ModelCoefficients
        );

        seg.setOptimizeCoefficients(true);

        seg.setModelType(pcl::SACMODEL_PLANE);

        seg.setMethodType(pcl::SAC_RANSAC);

        seg.setMaxIterations(100);

        seg.setDistanceThreshold(0.03);

        seg.setInputCloud(cloud);

        seg.segment(
            *ground_indices,
            *coefficients
        );


        if (ground_indices->indices.empty())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "No ground plane detected"
            );

            return;
        }


        // ==========================================
        // STEP 4: Extract non-ground points
        // ==========================================

        Cloud::Ptr obstacles(new Cloud);

        pcl::ExtractIndices<PointT> extract;

        extract.setInputCloud(cloud);

        extract.setIndices(ground_indices);

        extract.setNegative(true);

        extract.filter(*obstacles);


        RCLCPP_INFO(
            this->get_logger(),
            "Points after ground removal: %zu",
            obstacles->size()
        );


        if (obstacles->empty())
        {
            RCLCPP_WARN(
                this->get_logger(),
                "No obstacle points remaining"
            );

            publisher_->publish(ObstacleMsg());

            return;
        }


        // ==========================================
        // STEP 5: Create KD-tree
        // ==========================================

        pcl::search::KdTree<PointT>::Ptr tree(
            new pcl::search::KdTree<PointT>
        );

        tree->setInputCloud(obstacles);


        // ==========================================
        // STEP 6: Euclidean clustering
        // ==========================================

        pcl::EuclideanClusterExtraction<PointT> ec;

        ec.setClusterTolerance(0.05);

        ec.setMinClusterSize(50);

        ec.setMaxClusterSize(25000);

        ec.setSearchMethod(tree);

        ec.setInputCloud(obstacles);


        std::vector<pcl::PointIndices> clusters;

        ec.extract(clusters);


        RCLCPP_INFO(
            this->get_logger(),
            "Detected clusters: %zu",
            clusters.size()
        );


        // ==========================================
        // STEP 7: Create output message
        // ==========================================

        ObstacleMsg output;


        // ==========================================
        // STEP 8: Calculate bounding boxes
        // ==========================================

        for (size_t i = 0; i < clusters.size(); i++)
        {
            float min_x = std::numeric_limits<float>::max();
            float min_y = std::numeric_limits<float>::max();
            float min_z = std::numeric_limits<float>::max();

            float max_x = std::numeric_limits<float>::lowest();
            float max_y = std::numeric_limits<float>::lowest();
            float max_z = std::numeric_limits<float>::lowest();


            // Find minimum and maximum coordinates

            for (int index : clusters[i].indices)
            {
                const auto& point = obstacles->points[index];

                min_x = std::min(min_x, point.x);
                min_y = std::min(min_y, point.y);
                min_z = std::min(min_z, point.z);

                max_x = std::max(max_x, point.x);
                max_y = std::max(max_y, point.y);
                max_z = std::max(max_z, point.z);
            }


            // ======================================
            // STEP 9: Construct bounding box polygon
            // ======================================

            geometry_msgs::msg::Polygon polygon;

            for (int x = 0; x < 2; x++)
            {
                for (int y = 0; y < 2; y++)
                {
                    for (int z = 0; z < 2; z++)
                    {
                        geometry_msgs::msg::Point32 point;

                        point.x = x ? max_x : min_x;
                        point.y = y ? max_y : min_y;
                        point.z = z ? max_z : min_z;

                        polygon.points.push_back(point);
                    }
                }
            }


            // Add polygon to output message

            output.locations.push_back(polygon);


            // ======================================
            // STEP 10: Display cluster information
            // ======================================

            RCLCPP_INFO(
                this->get_logger(),
                "Cluster %zu | Points: %zu",
                i + 1,
                clusters[i].indices.size()
            );

            RCLCPP_INFO(
                this->get_logger(),
                "X: [%.2f, %.2f] Y: [%.2f, %.2f] Z: [%.2f, %.2f]",
                min_x, max_x,
                min_y, max_y,
                min_z, max_z
            );
        }


        // ==========================================
        // STEP 11: Publish obstacle locations
        // ==========================================

        publisher_->publish(output);

        RCLCPP_INFO(
            this->get_logger(),
            "Published %zu obstacle polygons",
            output.locations.size()
        );
    }


    // ROS 2 subscriber and publisher

    rclcpp::Subscription<
        sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;

    rclcpp::Publisher<
        ObstacleMsg>::SharedPtr publisher_;

};


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);

    rclcpp::spin(
        std::make_shared<ObstacleDetection>()
    );

    rclcpp::shutdown();

    return 0;
}
