// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <sstream>
#include <csignal>
#include <chrono>
#include <unistd.h>
#include <atomic>
#include <Python.h>
#include <so3_math.h>
#include <rclcpp/rclcpp.hpp>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/common/common.h>
#include <unordered_set>
#include <filesystem>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/vector3.hpp>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>
#ifdef USE_LIVOX_DRIVER2
#include <livox_ros_driver2/msg/custom_msg.hpp>
#endif

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
std::atomic<bool> runtime_pos_log{false};
bool   pcd_save_en = false, time_sync_en = false, extrinsic_est_en = true, path_en = true;
double pcd_voxel_size = 0.0;   // 0 = sin diezmar; solo afecta al mapa guardado
bool   traj_save_en = false, async_debug = false;
bool   s_plot_overflow_warned[2] = {false, false};
bool   time_log_overflow_warned = false;
bool   feats_overflow_warned = false;
static rclcpp::Clock::SharedPtr log_clock = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);

/********* MULTI-LIDAR Support ********/
bool multi_lidar = false;
string lid_topic[2], imu_topic;    // <-- topic for each lidar
double last_timestamp_lidar[2] = {0, 0}; // <-- one per lidar (array-based)
bool is_first_lidar[2] = {true, true};   // <-- one per lidar
int scan_count[2] = {0, 0};              // <-- one per lidar
deque<double> time_buffer;               // <-- shared, will mark lidar source per-scan
deque<PointCloudXYZI::Ptr> lidar_buffer; // <-- shared, will mark lidar source per-scan
deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer;
int current_lidar_num = 1;

// Update method: 0=bundle, 1=async, 2=adaptive
int update_method = 0;

// Adaptive thresholds
int voxelized_pt_num_thres = 0;
double effect_pt_num_ratio_thres = 0.0;

// Adaptive mode control
bool use_bundle_mode = true;
int bundle_disabled_tic = 0;
const int bundle_enabled_tic_thres = 10;

// Storage for visualization (last scans from each LiDAR in world frame)
PointCloudXYZI::Ptr last_lidar1_world(new PointCloudXYZI());
PointCloudXYZI::Ptr last_lidar2_world(new PointCloudXYZI());
/****************************************/

Eigen::Matrix4f tf_m360_child = Eigen::Matrix4f::Identity();
float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;
double time_diff_lidar_to_imu = 0.0;

// Fine-grained locking: separate mutexes for different resources
// to improve concurrency (fixes issue #52)
std::mutex mtx_lidar_;  // Protects: lidar_buffer, time_buffer, scan_count[], last_timestamp_lidar[], is_first_lidar[]
std::mutex mtx_imu_;    // Protects: imu_buffer, last_timestamp_imu
std::condition_variable cv_data_ready_;  // Signaled when new sensor data arrives

// Buffer size limits to prevent unbounded growth (fixes issue #47)
// If processing is slower than input, old data is dropped to prevent memory exhaustion
constexpr size_t MAX_LIDAR_BUFFER_SIZE = 500;  // ~50 seconds at 10Hz — headroom for processing spikes
constexpr size_t MAX_IMU_BUFFER_SIZE = 5000;   // ~25 seconds at 200Hz — matches lidar buffer window

string root_dir = ROOT_DIR;
string map_file_path;
string map_frame = "camera_init";   // Configurable map frame ID
string body_frame = "body";          // Configurable body frame ID
string traj_file_path, pcd_file_name;

/********* IMU Transformation ********/
bool imu_transform_enabled = false;
bool imu_transform_debug = false;    // Debug logging for IMU transform
int imu_debug_counter = 0;           // Counter for debug log throttling
double imu_acc_scale = 1.0;          // Scale factor for acceleration (9.80665 if in g units)
Eigen::Matrix3d imu_R_transform = Eigen::Matrix3d::Identity();  // Rotation matrix for IMU transform

std::atomic<double> res_mean_last{0.05};
double total_residual = 0.0;
double last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
std::atomic<int> effct_feat_num{0};
int    time_log_counter = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0, pcd_save_interval = -1, pcd_index = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_first_scan = true, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0); // Extrinsic Lidar 1 to base_link
vector<double>       extrinR(9, 0.0);
vector<double>       extrinT2(3, 0.0); // Extrinsic Lidar 2 to base_link
vector<double>       extrinR2(9, 0.0);
vector<double>       extrinT3(3, 0.0); // Extrinsic relative from Lidar 2 to Lidar 1
vector<double>       extrinR3(9, 0.0);
vector<double>       extrinT4(3, 0.0); // Extrinsic Lidar 1 to drone
vector<double>       extrinR4(9, 0.0);

Eigen::Matrix4d LiDAR1_wrt_drone = Eigen::Matrix4d::Identity();
Eigen::Matrix4d LiDAR2_wrt_LiDAR1 = Eigen::Matrix4d::Identity();

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;

KD_TREE<PointType> ikdtree;

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU_1(Zero3d);
M3D Lidar_R_wrt_IMU_1(Eye3d);
V3D Lidar_T_wrt_IMU_2(Zero3d);
M3D Lidar_R_wrt_IMU_2(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::msg::Path path;
nav_msgs::msg::Odometry odomAftMapped;
geometry_msgs::msg::Quaternion geoQuat;
geometry_msgs::msg::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

static Eigen::Matrix4f build_lidar_to_imu_transform(const M3D &rotation, const V3D &translation)
{
    Eigen::Matrix4f transform = Eigen::Matrix4f::Identity();
    transform.block<3, 3>(0, 0) = rotation.cast<float>();
    transform.block<3, 1>(0, 3) = translation.cast<float>();
    return transform;
}

void SigHandle(int sig)
{
    flg_exit = true;
    std::cout << "catch sig %d" << sig << std::endl;
    rclcpp::shutdown();
}

/**
 * @brief Convert Euler angles (ZYX convention) to rotation matrix
 * @param roll Roll angle in radians
 * @param pitch Pitch angle in radians
 * @param yaw Yaw angle in radians
 * @return 3x3 rotation matrix
 */
Eigen::Matrix3d eulerToRotationMatrix(double roll, double pitch, double yaw)
{
    double cr = std::cos(roll),  sr = std::sin(roll);
    double cp = std::cos(pitch), sp = std::sin(pitch);
    double cy = std::cos(yaw),   sy = std::sin(yaw);

    Eigen::Matrix3d R;
    R << cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr,
         sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr,
         -sp,    cp*sr,             cp*cr;

    return R;
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                         // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                              // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                              // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");
    fflush(fp);
}

// Expand a leading "~/" to $HOME and ensure the parent directory exists.
// PCL's writeBinary passes the path straight to std::ofstream, which neither
// expands "~" nor creates missing directories, so both must be handled here.
std::string prepare_pcd_path(const std::string& raw_path) {
    std::string path = raw_path;
    if (!path.empty() && path[0] == '~' && (path.size() == 1 || path[1] == '/')) {
        const char* home = std::getenv("HOME");
        if (home != nullptr) {
            path = std::string(home) + path.substr(1);
        }
    }

    std::error_code ec;
    std::filesystem::path parent = std::filesystem::path(path).parent_path();
    if (!parent.empty()) {
        std::filesystem::create_directories(parent, ec);
        if (ec) {
            std::cerr << "[prepare_pcd_path] Failed to create directory "
                      << parent << ": " << ec.message() << std::endl;
        }
    }
    return path;
}

std::string generate_timestamp_filename(const std::string& base_name) {
    auto now = std::chrono::system_clock::now();
    auto time_t_now = std::chrono::system_clock::to_time_t(now);
    std::tm* tm_now = std::localtime(&time_t_now);

    std::string name = base_name;
    size_t ext_pos = name.rfind(".pcd");
    if (ext_pos != std::string::npos) {
        name = name.substr(0, ext_pos);
    }

    std::ostringstream oss;
    oss << name << "_"
        << std::setfill('0')
        << std::setw(4) << (tm_now->tm_year + 1900)
        << std::setw(2) << (tm_now->tm_mon + 1)
        << std::setw(2) << tm_now->tm_mday << "_"
        << std::setw(2) << tm_now->tm_hour
        << std::setw(2) << tm_now->tm_min
        << std::setw(2) << tm_now->tm_sec
        << ".pcd";

    return oss.str();
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    // for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;

double lidar_mean_scantime = 0.0;
int    scan_num = 0;
bool sync_packages_multi(MeasureGroup &meas)
{
    // Lock both mutexes atomically to prevent deadlock (fixes issue #52)
    // This function accesses both lidar and IMU buffers
    std::scoped_lock lock(mtx_lidar_, mtx_imu_);

    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        // === MÉTODO BUNDLE ===
        // Wait for synchronized scans from both LiDARs and merge them
        if ((update_method == 0 || (update_method == 2 && use_bundle_mode)) && multi_lidar)
        {
            // Need at least 2 scans in buffer for bundle mode
            if (lidar_buffer.size() < 2) {
                return false;
            }

            // Check if we have scans from both LiDARs (search in more scans during motion)
            int lidar1_idx = -1, lidar2_idx = -1;
            size_t search_depth = std::min(lidar_buffer.size(), size_t(10)); // Increased from 5 to 10

            for (size_t i = 0; i < search_depth; i++) {
                if (lidar_buffer[i]->header.seq == 0 && lidar1_idx == -1) {
                    lidar1_idx = i;
                }
                if (lidar_buffer[i]->header.seq == 1 && lidar2_idx == -1) {
                    lidar2_idx = i;
                }
                if (lidar1_idx != -1 && lidar2_idx != -1) break;
            }

            // If we don't have both, wait
            if (lidar1_idx == -1 || lidar2_idx == -1) {
                // Buffer overflow protection: if buffer > 20 scans, clear old ones
                if (lidar_buffer.size() > 20) {
                    RCLCPP_WARN(rclcpp::get_logger("laser_mapping"),
                               "[BUNDLE] Buffer overflow (size=%zu), clearing oldest scan",
                               lidar_buffer.size());
                    lidar_buffer.pop_front();
                    time_buffer.pop_front();
                }
                return false;
            }

            // Check temporal synchronization with relaxed tolerance during motion
            double time1 = time_buffer[lidar1_idx];
            double time2 = time_buffer[lidar2_idx];
            double dt = fabs(time1 - time2);

            // Adaptive tolerance: 100ms (relaxed from 50ms for motion scenarios)
            const double time_tolerance = 0.10;

            if (dt > time_tolerance) {
                // Scans not synchronized, discard the older one
                RCLCPP_WARN(rclcpp::get_logger("laser_mapping"),
                           "[BUNDLE] Time desync: %.3f ms (tolerance: %.1f ms), buffer_size=%zu, discarding older scan",
                           dt * 1000, time_tolerance * 1000, lidar_buffer.size());
                if (time1 < time2) {
                    lidar_buffer.erase(lidar_buffer.begin() + lidar1_idx);
                    time_buffer.erase(time_buffer.begin() + lidar1_idx);
                } else {
                    lidar_buffer.erase(lidar_buffer.begin() + lidar2_idx);
                    time_buffer.erase(time_buffer.begin() + lidar2_idx);
                }
                return false;
            }

            // Merge point clouds
            PointCloudXYZI::Ptr merged(new PointCloudXYZI());
            PointCloudXYZI::Ptr scan1 = lidar_buffer[lidar1_idx];
            PointCloudXYZI::Ptr scan2 = lidar_buffer[lidar2_idx];

            // Transform LiDAR 2 to LiDAR 1 frame before merging
            PointCloudXYZI::Ptr scan2_transformed(new PointCloudXYZI());
            pcl::transformPointCloud(*scan2, *scan2_transformed, LiDAR2_wrt_LiDAR1);

            // Merge
            *merged = *scan1;
            *merged += *scan2_transformed;

            meas.lidar = merged;
            meas.lidar_beg_time = std::min(time1, time2);
            current_lidar_num = 0; // Indicate merged scan

            /*RCLCPP_INFO(rclcpp::get_logger("laser_mapping"),
                       "[BUNDLE] Merged scans: L1=%zu pts (idx=%d), L2=%zu pts (idx=%d), Total=%zu pts, dt=%.1f ms, buffer_size=%zu",
                       scan1->size(), lidar1_idx, scan2->size(), lidar2_idx, merged->size(),
                       dt * 1000, lidar_buffer.size());*/

            // Store indices for later removal (after IMU check)
            meas.bundle_lidar1_idx = lidar1_idx;
            meas.bundle_lidar2_idx = lidar2_idx;
        }
        // === MÉTODO ASYNC ===
        // Use whichever LiDAR scan is available first
        else
        {
            meas.lidar = lidar_buffer.front();
            meas.lidar_beg_time = time_buffer.front();

            // Check data from Lidar 2 (lidar_id=1) and transform it to Lidar 1 frame
            if (meas.lidar->header.seq == 1)
            {
                // LiDAR2: transform to LiDAR1 frame
                PointCloudXYZI::Ptr transformed(new PointCloudXYZI());
                pcl::transformPointCloud(*meas.lidar, *transformed, LiDAR2_wrt_LiDAR1);
                meas.lidar = transformed;
                current_lidar_num = 2;
                if (async_debug) {
                    RCLCPP_INFO(rclcpp::get_logger("laser_mapping"), "[ASYNC] Using LiDAR 2 scan");
                }
            }
            else
            {
                current_lidar_num = 1;
                if (async_debug) {
                    RCLCPP_INFO(rclcpp::get_logger("laser_mapping"), "[ASYNC] Using LiDAR 1 scan");
                }
            }

            // Mark as non-bundle for cleanup
            meas.bundle_lidar1_idx = -1;
            meas.bundle_lidar2_idx = -1;
        }

        // Calculate lidar end time
        if (meas.lidar->points.size() <= 1) // time too little
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
            RCLCPP_WARN(rclcpp::get_logger("laser_mapping"), "Too few input point cloud!");
        }
        else if (meas.lidar->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime)
        {
            lidar_end_time = meas.lidar_beg_time + lidar_mean_scantime;
        }
        else
        {
            scan_num ++;
            lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
            lidar_mean_scantime += (meas.lidar->points.back().curvature / double(1000) - lidar_mean_scantime) / scan_num;
        }

        meas.lidar_end_time = lidar_end_time;
        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    // NOW remove scans from buffer after confirming IMU data is ready
    if (meas.bundle_lidar1_idx != -1 && meas.bundle_lidar2_idx != -1) {
        // Bundle mode: remove both scans (remove higher index first)
        int idx1 = meas.bundle_lidar1_idx;
        int idx2 = meas.bundle_lidar2_idx;
        const size_t lidar_size = lidar_buffer.size();
        const size_t time_size = time_buffer.size();
        if (lidar_size != time_size ||
            idx1 < 0 || idx2 < 0 ||
            idx1 >= static_cast<int>(lidar_size) ||
            idx2 >= static_cast<int>(lidar_size)) {
            RCLCPP_ERROR(rclcpp::get_logger("laser_mapping"),
                         "[BUNDLE] Buffer index out of range (idx1=%d, idx2=%d, lidar_size=%zu, time_size=%zu). Clearing buffers.",
                         idx1, idx2, lidar_size, time_size);
            lidar_buffer.clear();
            time_buffer.clear();
            lidar_pushed = false;
            return false;
        }
        if (idx1 < idx2) {
            std::swap(idx1, idx2);
        }
        lidar_buffer.erase(lidar_buffer.begin() + idx1);
        time_buffer.erase(time_buffer.begin() + idx1);
        lidar_buffer.erase(lidar_buffer.begin() + idx2);
        time_buffer.erase(time_buffer.begin() + idx2);
    } else {
        // Async mode: remove single scan from front
        lidar_buffer.pop_front();
        time_buffer.pop_front();
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = get_time_sec(imu_buffer.front()->header.stamp);
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = get_time_sec(imu_buffer.front()->header.stamp);
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_pushed = false;
    return true;
}

// Adaptive mode: Dynamically switch between BUNDLE and ASYNC based on point quality
void check_adaptive_mode(const PointCloudXYZI::Ptr& cloud, int effect_feat_num)
{
    if (update_method != 2) return;  // Only for adaptive mode

    int voxelized_num = cloud->size();

    // Avoid division by zero
    if (voxelized_num == 0) {
        return;
    }

    double effect_ratio = (double)effect_feat_num / voxelized_num;

    // If there are enough effective points, use ASYNC mode (faster)
    if (voxelized_num >= voxelized_pt_num_thres &&
        effect_ratio >= effect_pt_num_ratio_thres)
    {
        if (use_bundle_mode) {
            bundle_disabled_tic = 0;
            RCLCPP_INFO(rclcpp::get_logger("laser_mapping"),
                       "[ADAPTIVE] Switching to ASYNC mode (voxelized=%d, effect=%d, ratio=%.2f%%)",
                       voxelized_num, effect_feat_num, effect_ratio * 100);
        }
        use_bundle_mode = false;
    }
    // If lacking effective points, use BUNDLE mode (more data)
    else
    {
        if (!use_bundle_mode) {
            bundle_disabled_tic++;
            if (bundle_disabled_tic >= bundle_enabled_tic_thres) {
                RCLCPP_INFO(rclcpp::get_logger("laser_mapping"),
                           "[ADAPTIVE] Switching to BUNDLE mode (voxelized=%d, effect=%d, ratio=%.2f%%, tic=%d)",
                           voxelized_num, effect_feat_num, effect_ratio * 100, bundle_disabled_tic);
                use_bundle_mode = true;
            }
        }
        else {
            // Already in bundle mode, keep it
            bundle_disabled_tic = 0;
        }
    }
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

// Diezma el mapa acumulado con una rejilla de voxel antes de escribirlo.
// No se puede usar pcl::VoxelGrid: direcciona las celdas con un solo int32, de
// modo que una hoja de 1 cm sobre un mapa de ~190 m desborda el indice y PCL
// devuelve la nube SIN filtrar, solo con un aviso. Una clave de 64 bits no
// tiene ese limite. Se conserva el primer punto de cada celda; el EKF no ve
// nada de esto, solo afecta al fichero que se guarda.
static size_t voxel_downsample_map(PointCloudXYZI::Ptr cloud, double leaf)
{
    if (leaf <= 0.0 || cloud->empty()) return cloud->size();

    Eigen::Vector4f min_p, max_p;
    pcl::getMinMax3D(*cloud, min_p, max_p);
    const double inv  = 1.0 / leaf;
    const double span = std::max({max_p[0] - min_p[0],
                                  max_p[1] - min_p[1],
                                  max_p[2] - min_p[2]});
    // 21 bits por eje: 2^21 celdas, unos 21 km con hoja de 1 cm.
    if (!(span * inv < double(1 << 21))) return cloud->size();

    std::unordered_set<uint64_t> occupied;
    occupied.reserve(cloud->size());   // el tamano final, para no rehashear
    size_t kept = 0;
    for (size_t i = 0; i < cloud->size(); ++i)
    {
        const auto &pt = cloud->points[i];
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) continue;
        const uint64_t cx = uint64_t((pt.x - min_p[0]) * inv);
        const uint64_t cy = uint64_t((pt.y - min_p[1]) * inv);
        const uint64_t cz = uint64_t((pt.z - min_p[2]) * inv);
        if (occupied.insert((cx << 42) | (cy << 21) | cz).second)
            cloud->points[kept++] = pt;
    }
    cloud->points.resize(kept);
    cloud->width  = kept;
    cloud->height = 1;
    cloud->is_dense = true;
    return kept;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI());
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        sensor_msgs::msg::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudWorld, laserCloudmsg);
        // laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
        laserCloudmsg.header.frame_id = map_frame;
        pubLaserCloudFull->publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. noted that pcd save will influence the real-time performences **/
    
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;

        static int scan_wait_num = 0;
        scan_wait_num ++;
        if (pcl_wait_save->size() > 0 && pcd_save_interval > 0  && scan_wait_num >= pcd_save_interval)
        {
            pcd_index ++;
            string all_points_dir(string(string(ROOT_DIR) + "PCD/scans_") + to_string(pcd_index) + string(".pcd"));
            pcl::PCDWriter pcd_writer;
            cout << "current scan saved to /PCD/" << all_points_dir << endl;
            pcd_writer.writeBinary(prepare_pcd_path(all_points_dir), *pcl_wait_save);
            pcl_wait_save->clear();
            scan_wait_num = 0;
        }
    }
}

void publish_frame_body(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = body_frame;
    pubLaserCloudFull_body->publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect)
{
    const int effective_num = effct_feat_num.load(std::memory_order_relaxed);
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effective_num, 1));
    for (int i = 0; i < effective_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::msg::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = get_ros_time(lidar_end_time);
    laserCloudFullRes3.header.frame_id = map_frame;
    pubLaserCloudEffect->publish(laserCloudFullRes3);
}

void publish_map(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap)
{
    PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
    int size = laserCloudFullRes->points.size();
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                            &laserCloudWorld->points[i]);
    }
    *pcl_wait_pub += *laserCloudWorld;

    sensor_msgs::msg::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*pcl_wait_pub, laserCloudmsg);
    laserCloudmsg.header.stamp = get_ros_time(lidar_end_time);
    laserCloudmsg.header.frame_id = map_frame;
    pubLaserCloudMap->publish(laserCloudmsg);
}

// Publish LiDAR 1 colored (Green)
void publish_lidar1_colored(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub)
{
    if (last_lidar1_world->empty()) return;

    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*last_lidar1_world, cloud_msg);
    cloud_msg.header.stamp = get_ros_time(lidar_end_time);
    cloud_msg.header.frame_id = map_frame;
    pub->publish(cloud_msg);
}

// Publish LiDAR 2 colored (Red)
void publish_lidar2_colored(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub)
{
    if (last_lidar2_world->empty()) return;

    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(*last_lidar2_world, cloud_msg);
    cloud_msg.header.stamp = get_ros_time(lidar_end_time);
    cloud_msg.header.frame_id = map_frame;
    pub->publish(cloud_msg);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped, std::unique_ptr<tf2_ros::TransformBroadcaster> & tf_br)
{
    odomAftMapped.header.frame_id = map_frame;
    odomAftMapped.child_frame_id = body_frame;
    odomAftMapped.header.stamp = get_ros_time(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    pubOdomAftMapped->publish(odomAftMapped);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    geometry_msgs::msg::TransformStamped trans;
    trans.header.frame_id = map_frame;
    trans.child_frame_id = body_frame;
    trans.transform.translation.x = odomAftMapped.pose.pose.position.x;
    trans.transform.translation.y = odomAftMapped.pose.pose.position.y;
    trans.transform.translation.z = odomAftMapped.pose.pose.position.z;
    trans.transform.rotation.w = odomAftMapped.pose.pose.orientation.w;
    trans.transform.rotation.x = odomAftMapped.pose.pose.orientation.x;
    trans.transform.rotation.y = odomAftMapped.pose.pose.orientation.y;
    trans.transform.rotation.z = odomAftMapped.pose.pose.orientation.z;
    tf_br->sendTransform(trans);
}

void publish_path(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = get_ros_time(lidar_end_time); // ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = map_frame;

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath->publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 
    const int max_feat = static_cast<int>(sizeof(point_selected_surf) / sizeof(point_selected_surf[0]));
    int feats_limit = feats_down_size;
    if (feats_limit > max_feat) {
        feats_limit = max_feat;
        if (!feats_overflow_warned) {
            RCLCPP_WARN(rclcpp::get_logger("laser_mapping"),
                        "feats_down_size=%d exceeds point_selected_surf capacity (%d). Truncating for safety.",
                        feats_down_size, max_feat);
            feats_overflow_warned = true;
        }
    }

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_limit; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    int effective_num = 0;

    for (int i = 0; i < feats_limit; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effective_num] = feats_down_body->points[i];
            corr_normvect->points[effective_num] = normvec->points[i];
            total_residual += res_last[i];
            effective_num ++;
        }
    }

    if (effective_num < 1)
    {
        ekfom_data.valid = false;
        std::cerr << "No Effective Points!" << std::endl;
        return;
    }

    effct_feat_num.store(effective_num, std::memory_order_relaxed);
    res_mean_last.store(total_residual / effective_num, std::memory_order_relaxed);
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effective_num, 12); //23
    ekfom_data.h.resize(effective_num);

    for (int i = 0; i < effective_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        if (extrinsic_est_en)
        {
            V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);
        }
        else
        {
            ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
        }

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }
    solve_time += omp_get_wtime() - solve_start_;
}

/*
* @brief : Save the whole trajectory to a txt file (TUM format)
*/
void save_trajectory(const std::string &traj_file) {
    std::string filename(traj_file);
    std::fstream output_fstream;

    output_fstream.open(filename, std::ios_base::out);

    if (!output_fstream.is_open()) {
        std::cerr << "Failed to open " << filename << '\n';
    }

    else {
        output_fstream << "#timestamp x y z q_x q_y q_z q_w" << std::endl;
        for (const auto &p : path.poses) {
            output_fstream << std::setprecision(15) << p.header.stamp.sec + p.header.stamp.nanosec * 1e-9 << " "
                           << p.pose.position.x << " "
                           << p.pose.position.y << " "
                           << p.pose.position.z << " "
                           << p.pose.orientation.x << " "
                           << p.pose.orientation.y << " "
                           << p.pose.orientation.z << " "
                           << p.pose.orientation.w << std::endl;
        }
    }
}

class LaserMappingNode : public rclcpp::Node
{
public:
    // Lifecycle-like states for hybrid approach (issue #42)
    enum class NodeState {
        UNCONFIGURED,
        CONFIGURED,
        ACTIVE,
        INACTIVE,
        SHUTDOWN
    };

    LaserMappingNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions()) : Node("laser_mapping", options)
    {
        RCLCPP_INFO(this->get_logger(), "Initializing LaserMappingNode...");

        // Lifecycle-like initialization sequence
        if (!on_configure()) {
            RCLCPP_ERROR(this->get_logger(), "Configuration failed!");
            throw std::runtime_error("Node configuration failed");
        }

        if (!on_activate()) {
            RCLCPP_ERROR(this->get_logger(), "Activation failed!");
            throw std::runtime_error("Node activation failed");
        }

        RCLCPP_INFO(this->get_logger(), "Node fully initialized and active.");
    }

    ~LaserMappingNode()
    {
        on_deactivate();
        on_cleanup();
        on_shutdown();
    }

    // Get current node state
    NodeState get_state() const { return node_state_; }

    //==========================================================================
    // Lifecycle-like methods (hybrid approach - compatible with regular Node)
    //==========================================================================

    /**
     * @brief Configure the node - declare and load parameters
     * @return true if configuration succeeded
     */
    bool on_configure()
    {
        if (node_state_ != NodeState::UNCONFIGURED) {
            RCLCPP_WARN(this->get_logger(), "on_configure called in invalid state");
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Configuring...");

        // Declare all parameters
        declare_parameters();

        // Load parameter values
        load_parameters();

        // Initialize data structures
        initialize_data_structures();

        node_state_ = NodeState::CONFIGURED;
        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Configuration complete.");
        return true;
    }

    /**
     * @brief Activate the node - create publishers, subscribers, timers
     * @return true if activation succeeded
     */
    bool on_activate()
    {
        if (node_state_ != NodeState::CONFIGURED && node_state_ != NodeState::INACTIVE) {
            RCLCPP_WARN(this->get_logger(), "on_activate called in invalid state");
            return false;
        }

        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Activating...");

        // Create publishers
        create_publishers();

        // Create subscribers
        create_subscribers();

        // Create timers and services
        create_timers_and_services();

        node_state_ = NodeState::ACTIVE;
        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Node is now ACTIVE.");
        return true;
    }

    /**
     * @brief Deactivate the node - stop processing but keep configuration
     * @return true if deactivation succeeded
     */
    bool on_deactivate()
    {
        if (node_state_ != NodeState::ACTIVE) {
            return true;  // Already inactive
        }

        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Deactivating...");

        // Stop timers
        if (timer_) timer_->cancel();
        if (map_pub_timer_) map_pub_timer_->cancel();

        node_state_ = NodeState::INACTIVE;
        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Node is now INACTIVE.");
        return true;
    }

    /**
     * @brief Cleanup resources - release memory, close files
     * @return true if cleanup succeeded
     */
    bool on_cleanup()
    {
        if (node_state_ == NodeState::ACTIVE) {
            on_deactivate();
        }

        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Cleaning up...");

        // Close file handles
        if (fout_out.is_open()) fout_out.close();
        if (fout_pre.is_open()) fout_pre.close();
        if (fout_dbg.is_open()) fout_dbg.close();
        if (fp != nullptr) {
            fclose(fp);
            fp = nullptr;
        }

        node_state_ = NodeState::UNCONFIGURED;
        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Cleanup complete.");
        return true;
    }

    /**
     * @brief Shutdown the node - final cleanup before destruction
     * @return true if shutdown succeeded
     */
    bool on_shutdown()
    {
        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Shutting down...");

        node_state_ = NodeState::SHUTDOWN;
        RCLCPP_INFO(this->get_logger(), "[Lifecycle] Shutdown complete.");
        return true;
    }

private:
    // Current lifecycle state
    NodeState node_state_ = NodeState::UNCONFIGURED;

    //==========================================================================
    // Lifecycle helper methods
    //==========================================================================

    void declare_parameters()
    {
        this->declare_parameter<bool>("publish.path_en", true);
        this->declare_parameter<bool>("publish.scan_publish_en", true);
        this->declare_parameter<bool>("publish.dense_publish_en", true);
        this->declare_parameter<bool>("publish.scan_bodyframe_pub_en", true);
        this->declare_parameter<int>("max_iteration", 4);
        this->declare_parameter<string>("map_file_path", string(ROOT_DIR) + "PCD/map.pcd");
        this->declare_parameter<bool>("multi_lidar", false);
        this->declare_parameter<int>("update_method", 1);
        this->declare_parameter<int>("voxelized_pt_num_thres", 100);
        this->declare_parameter<double>("effect_pt_num_ratio_thres", 0.5);
        this->declare_parameter<string>("common.lid_topic", "/livox/lidar");
        this->declare_parameter<string>("common.lid_topic2", "/livox/lidar2");
        this->declare_parameter<string>("common.imu_topic", "/livox/imu");
        this->declare_parameter<string>("common.map_frame", "camera_init");
        this->declare_parameter<string>("common.body_frame", "body");
        this->declare_parameter<bool>("common.time_sync_en", false);
        this->declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
        this->declare_parameter<double>("filter_size_corner", 0.5);
        this->declare_parameter<double>("filter_size_surf", 0.2);
        this->declare_parameter<double>("filter_size_map", 0.2);
        this->declare_parameter<double>("cube_side_length", 200.);
        this->declare_parameter<float>("mapping.det_range", 300.);
        this->declare_parameter<double>("mapping.fov_degree", 180.);
        this->declare_parameter<double>("mapping.gyr_cov", 0.1);
        this->declare_parameter<double>("mapping.acc_cov", 0.1);
        this->declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
        this->declare_parameter<double>("mapping.b_acc_cov", 0.0001);
        this->declare_parameter<double>("preprocess.blind", 0.01);
        this->declare_parameter<double>("preprocess.blind2", 0.01);
        this->declare_parameter<int>("preprocess.lidar_type", MID360);
        this->declare_parameter<int>("preprocess.lidar_type2", MID360);
        this->declare_parameter<int>("preprocess.scan_line", 16);
        this->declare_parameter<int>("preprocess.scan_line2", 16);
        this->declare_parameter<int>("preprocess.timestamp_unit", US);
        this->declare_parameter<int>("preprocess.timestamp_unit2", US);
        this->declare_parameter<int>("preprocess.scan_rate", 10);
        this->declare_parameter<int>("preprocess.scan_rate2", 10);
        this->declare_parameter<int>("preprocess.point_filter_num", 2);
        this->declare_parameter<int>("preprocess.point_filter_num2", 2);
        this->declare_parameter<bool>("feature_extract_enable", false);
        this->declare_parameter<bool>("runtime_pos_log_enable", false);
        this->declare_parameter<bool>("mapping.extrinsic_est_en", true);
        this->declare_parameter<bool>("pcd_save.pcd_save_en", false);
        this->declare_parameter<string>("pcd_save.pcd_file_name", "pointclouds.pcd");
        this->declare_parameter<int>("pcd_save.interval", -1);
        this->declare_parameter<bool>("pcd_save.reset_after_save", true);
        this->declare_parameter<double>("pcd_save.voxel_size", 0.0);
        this->declare_parameter<vector<double>>("mapping.extrinsic_T_1", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R_1", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_T_2", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R_2", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_T_L2_wrt_L1", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R_L2_wrt_L1", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_T_L1_wrt_drone", vector<double>());
        this->declare_parameter<vector<double>>("mapping.extrinsic_R_L1_wrt_drone", vector<double>());
        // IMU transformation parameters
        this->declare_parameter<bool>("imu_transform.enable", false);
        this->declare_parameter<double>("imu_transform.roll_deg", 0.0);
        this->declare_parameter<double>("imu_transform.pitch_deg", 0.0);
        this->declare_parameter<double>("imu_transform.yaw_deg", 0.0);
        this->declare_parameter<double>("imu_transform.acc_scale", 1.0);
        this->declare_parameter<bool>("imu_transform.debug_log", false);

        this->declare_parameter<bool>("traj_save.traj_save_en", false);
        this->declare_parameter<string>("traj_save.traj_file_path", "");
    }

    void load_parameters()
    {
        this->get_parameter_or<bool>("publish.path_en", path_en, true);
        this->get_parameter_or<bool>("publish.scan_publish_en", scan_pub_en, true);
        this->get_parameter_or<bool>("publish.dense_publish_en", dense_pub_en, true);
        this->get_parameter_or<bool>("publish.scan_bodyframe_pub_en", scan_body_pub_en, true);
        this->get_parameter_or<int>("max_iteration", NUM_MAX_ITERATIONS, 4);
        this->get_parameter_or<string>("map_file_path", map_file_path, string(ROOT_DIR) + "PCD/map.pcd");
        this->get_parameter_or<bool>("multi_lidar", multi_lidar, false);
        this->get_parameter_or<int>("update_method", update_method, 1);
        this->get_parameter_or<int>("voxelized_pt_num_thres", voxelized_pt_num_thres, 100);
        this->get_parameter_or<double>("effect_pt_num_ratio_thres", effect_pt_num_ratio_thres, 0.5);
        this->get_parameter_or<string>("common.lid_topic", lid_topic[LIDAR1], "/livox/lidar");
        this->get_parameter_or<string>("common.lid_topic2", lid_topic[LIDAR2], "/livox/lidar2");
        this->get_parameter_or<string>("common.imu_topic", imu_topic,"/livox/imu");
        this->get_parameter_or<string>("common.map_frame", map_frame, "camera_init");
        this->get_parameter_or<string>("common.body_frame", body_frame, "body");
        this->get_parameter_or<bool>("common.time_sync_en", time_sync_en, false);
        this->get_parameter_or<double>("common.time_offset_lidar_to_imu", time_diff_lidar_to_imu, 0.0);
        this->get_parameter_or<double>("filter_size_surf",filter_size_surf_min,0.2);
        this->get_parameter_or<double>("filter_size_map",filter_size_map_min,0.2);
        this->get_parameter_or<double>("cube_side_length",cube_len,200.f);
        this->get_parameter_or<float>("mapping.det_range",DET_RANGE,300.f);
        this->get_parameter_or<double>("mapping.fov_degree",fov_deg,180.f);
        this->get_parameter_or<double>("mapping.gyr_cov",gyr_cov,0.1);
        this->get_parameter_or<double>("mapping.acc_cov",acc_cov,0.1);
        this->get_parameter_or<double>("mapping.b_gyr_cov",b_gyr_cov,0.0001);
        this->get_parameter_or<double>("mapping.b_acc_cov",b_acc_cov,0.0001);
        this->get_parameter_or<double>("preprocess.blind", p_pre->blind[LIDAR1], 0.01);
        this->get_parameter_or<double>("preprocess.blind2", p_pre->blind[LIDAR2], 0.01);
        this->get_parameter_or<int>("preprocess.lidar_type", p_pre->lidar_type[LIDAR1], MID360);
        this->get_parameter_or<int>("preprocess.lidar_type2", p_pre->lidar_type[LIDAR2], MID360);
        // Validate lidar_type parameters (valid range: 1=AVIA, 2=VELO16, 3=OUST64, 4=MID360, 5=GAZEBOSIM)
        if (p_pre->lidar_type[LIDAR1] < 1 || p_pre->lidar_type[LIDAR1] > 5) {
            RCLCPP_ERROR(this->get_logger(), "Invalid lidar_type: %d. Must be 1-5 (AVIA=1, VELO16=2, OUST64=3, MID360=4, GAZEBOSIM=5)", p_pre->lidar_type[LIDAR1]);
            throw std::invalid_argument("preprocess.lidar_type must be 1-5");
        }
        if (p_pre->lidar_type[LIDAR2] < 1 || p_pre->lidar_type[LIDAR2] > 5) {
            RCLCPP_ERROR(this->get_logger(), "Invalid lidar_type2: %d. Must be 1-5 (AVIA=1, VELO16=2, OUST64=3, MID360=4, GAZEBOSIM=5)", p_pre->lidar_type[LIDAR2]);
            throw std::invalid_argument("preprocess.lidar_type2 must be 1-5");
        }
        this->get_parameter_or<int>("preprocess.scan_line", p_pre->N_SCANS[LIDAR1], 16);
        this->get_parameter_or<int>("preprocess.scan_line2", p_pre->N_SCANS[LIDAR2], 16);
        this->get_parameter_or<int>("preprocess.timestamp_unit", p_pre->time_unit[LIDAR1], US);
        this->get_parameter_or<int>("preprocess.timestamp_unit2", p_pre->time_unit[LIDAR2], US);
        this->get_parameter_or<int>("preprocess.scan_rate", p_pre->SCAN_RATE[LIDAR1], 10);
        this->get_parameter_or<int>("preprocess.scan_rate2", p_pre->SCAN_RATE[LIDAR2], 10);
        this->get_parameter_or<int>("preprocess.point_filter_num", p_pre->point_filter_num[LIDAR1], 2);
        this->get_parameter_or<int>("preprocess.point_filter_num2", p_pre->point_filter_num[LIDAR2], 2);
        this->get_parameter_or<bool>("feature_extract_enable", p_pre->feature_enabled, false);
        bool runtime_pos_log_param = false;
        this->get_parameter_or<bool>("runtime_pos_log_enable", runtime_pos_log_param, false);
        runtime_pos_log.store(runtime_pos_log_param, std::memory_order_relaxed);
        this->get_parameter_or<bool>("mapping.extrinsic_est_en", extrinsic_est_en, true);
        this->get_parameter_or<bool>("pcd_save.pcd_save_en", pcd_save_en, false);
        this->get_parameter_or<string>("pcd_save.pcd_file_name", pcd_file_name, "pointclouds.pcd");
        this->get_parameter_or<int>("pcd_save.interval", pcd_save_interval, -1);
        this->get_parameter_or<double>("pcd_save.voxel_size", pcd_voxel_size, 0.0);
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T_1", extrinT, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R_1", extrinR, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T_2", extrinT2, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R_2", extrinR2, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T_L2_wrt_L1", extrinT3, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R_L2_wrt_L1", extrinR3, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_T_L1_wrt_drone", extrinT4, vector<double>());
        this->get_parameter_or<vector<double>>("mapping.extrinsic_R_L1_wrt_drone", extrinR4, vector<double>());
        this->get_parameter_or<bool>("traj_save.traj_save_en", traj_save_en, false);
        this->get_parameter_or<string>("traj_save.traj_file_path", traj_file_path, "");

        // Get IMU transformation parameters
        double imu_roll_deg = 0.0, imu_pitch_deg = 0.0, imu_yaw_deg = 0.0;
        this->get_parameter_or<bool>("imu_transform.enable", imu_transform_enabled, false);
        this->get_parameter_or<double>("imu_transform.roll_deg", imu_roll_deg, 0.0);
        this->get_parameter_or<double>("imu_transform.pitch_deg", imu_pitch_deg, 0.0);
        this->get_parameter_or<double>("imu_transform.yaw_deg", imu_yaw_deg, 0.0);
        this->get_parameter_or<double>("imu_transform.acc_scale", imu_acc_scale, 1.0);
        this->get_parameter_or<bool>("imu_transform.debug_log", imu_transform_debug, false);

        // Compute IMU rotation matrix if transformation is enabled
        if (imu_transform_enabled) {
            double roll = imu_roll_deg * M_PI / 180.0;
            double pitch = imu_pitch_deg * M_PI / 180.0;
            double yaw = imu_yaw_deg * M_PI / 180.0;
            // Use transpose (inverse) since we transform sensor readings from tilted to upright frame
            imu_R_transform = eulerToRotationMatrix(roll, pitch, yaw).transpose();

            RCLCPP_INFO(this->get_logger(), "============ IMU TRANSFORM CONFIGURATION ============");
            RCLCPP_INFO(this->get_logger(), "IMU Transform ENABLED: roll=%.1f°, pitch=%.1f°, yaw=%.1f°",
                       imu_roll_deg, imu_pitch_deg, imu_yaw_deg);
            RCLCPP_INFO(this->get_logger(), "  acc_scale=%.4f, debug_log=%s",
                       imu_acc_scale, imu_transform_debug ? "TRUE" : "FALSE");
            RCLCPP_INFO(this->get_logger(), "IMU Rotation matrix (R^T applied to sensor readings):");
            RCLCPP_INFO(this->get_logger(), "  [%.4f, %.4f, %.4f]", imu_R_transform(0,0), imu_R_transform(0,1), imu_R_transform(0,2));
            RCLCPP_INFO(this->get_logger(), "  [%.4f, %.4f, %.4f]", imu_R_transform(1,0), imu_R_transform(1,1), imu_R_transform(1,2));
            RCLCPP_INFO(this->get_logger(), "  [%.4f, %.4f, %.4f]", imu_R_transform(2,0), imu_R_transform(2,1), imu_R_transform(2,2));

            // Show expected transform effect
            Eigen::Vector3d test_grav(0, 1, 0);  // Raw gravity in +Y
            Eigen::Vector3d transformed_grav = imu_R_transform * test_grav;
            RCLCPP_INFO(this->get_logger(), "Expected transform: gravity [0,1,0] -> [%.2f,%.2f,%.2f]",
                       transformed_grav.x(), transformed_grav.y(), transformed_grav.z());
            RCLCPP_INFO(this->get_logger(), "=======================================================");
        }

        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type 1: %d", p_pre->lidar_type[LIDAR1]);
        RCLCPP_INFO(this->get_logger(), "p_pre->lidar_type 2: %d", p_pre->lidar_type[LIDAR2]);
        RCLCPP_INFO(this->get_logger(), "Frame IDs - map: %s, body: %s", map_frame.c_str(), body_frame.c_str());

        // Log update method
        const char* method_names[] = {"BUNDLE", "ASYNC", "ADAPTIVE"};
        if (update_method >= 0 && update_method <= 2) {
            RCLCPP_INFO(this->get_logger(), "Update method: %d (%s)", update_method, method_names[update_method]);
            if (update_method == 2) {
                RCLCPP_INFO(this->get_logger(), "Adaptive thresholds: voxelized_pts >= %d, effect_ratio >= %.2f",
                           voxelized_pt_num_thres, effect_pt_num_ratio_thres);
            }
        }
    }

    void initialize_data_structures()
    {
        path.header.stamp = this->get_clock()->now();
        path.header.frame_id = map_frame;

        FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
        HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

        _featsArray.reset(new PointCloudXYZI());

        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));
        downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
        downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
        memset(point_selected_surf, true, sizeof(point_selected_surf));
        memset(res_last, -1000.0f, sizeof(res_last));

        // Load extrinsics for LiDAR 1
        Lidar_T_wrt_IMU_1<<VEC_FROM_ARRAY(extrinT);
        Lidar_R_wrt_IMU_1<<MAT_FROM_ARRAY(extrinR);

        // Load extrinsics for LiDAR 2
        Lidar_T_wrt_IMU_2<<VEC_FROM_ARRAY(extrinT2);
        Lidar_R_wrt_IMU_2<<MAT_FROM_ARRAY(extrinR2);

        // Set extrinsics for primary LiDAR (LiDAR 1) in IMU processor
        p_imu->set_extrinsic(Lidar_T_wrt_IMU_1, Lidar_R_wrt_IMU_1);
        p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
        p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
        p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
        p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

        fill(epsi, epsi+23, 0.001);
        kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

        /*** debug record ***/
        // FILE *fp;
        string pos_log_dir = root_dir + "/Log/pos_log.txt";
        fp = fopen(pos_log_dir.c_str(),"w");
        if (fp == nullptr) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open pos log file: %s", pos_log_dir.c_str());
        }

        // ofstream fout_pre, fout_out, fout_dbg;
        fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
        fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
        fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
        if (fout_pre && fout_out)
            cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
        else
            cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;
    }

    void create_subscribers()
    {
        /*** ROS subscribe initialization ***/

        // QoS profiles for sensor data (issue #41)
        // LiDAR: BestEffort + Volatile for high-frequency point cloud data
        // - BestEffort: acceptable to drop messages under load (prefer low latency)
        // - Volatile: no need for late-joining subscribers to receive old data
        auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(20))
            .reliability(rclcpp::ReliabilityPolicy::BestEffort)
            .durability(rclcpp::DurabilityPolicy::Volatile);

        // IMU: BestEffort + Volatile for high-frequency IMU data
        // Higher queue depth to handle IMU's higher frequency (~200Hz vs ~10Hz for LiDAR)
        auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(200))
            .reliability(rclcpp::ReliabilityPolicy::BestEffort)
            .durability(rclcpp::DurabilityPolicy::Volatile);

        RCLCPP_INFO(this->get_logger(), "QoS: LiDAR=BestEffort/Volatile(20), IMU=BestEffort/Volatile(200)");

        // Helper lambda to check if lidar type supports CustomMsg
        auto is_livox_custom_msg_type = [](int type) {
            return (type == AVIA || type == MID360);
        };

        if (!multi_lidar)
        {
            // Single lidar setup
            // NOTE: AVIA (lidar_type=1) and MID360 (lidar_type=4) support CustomMsg format
            if (is_livox_custom_msg_type(p_pre->lidar_type[LIDAR1]))
            {
                RCLCPP_INFO(this->get_logger(), "Using Single LiDAR setup with Livox CustomMsg type (AVIA/MID360).");
#ifdef USE_LIVOX_DRIVER2
                sub_pcl_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                    lid_topic[LIDAR1], lidar_qos, std::bind(&LaserMappingNode::livox_pcl_cbk, this, std::placeholders::_1));
#else
                RCLCPP_WARN(this->get_logger(),
                            "livox_ros_driver2 has not been built. Please build livox_ros_driver2 or set lidar_type to a supported type.");
#endif
            }
            else
            {
                RCLCPP_INFO(this->get_logger(), "Using Single LiDAR setup with PointCloud2 type (Velodyne, Ouster, etc.).");
                sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                    lid_topic[LIDAR1], lidar_qos, std::bind(&LaserMappingNode::standard_pcl_cbk, this, std::placeholders::_1));
            }
        }
        else
        {
            V3D LiDAR2_T_wrt_LiDAR1; LiDAR2_T_wrt_LiDAR1<<VEC_FROM_ARRAY(extrinT3);
            M3D Lidar2_R_wrt_LiDAR1; Lidar2_R_wrt_LiDAR1<<MAT_FROM_ARRAY(extrinR3);
            LiDAR2_wrt_LiDAR1.block<3,3>(0,0) = Lidar2_R_wrt_LiDAR1;
            LiDAR2_wrt_LiDAR1.block<3,1>(0,3) = LiDAR2_T_wrt_LiDAR1;

            RCLCPP_INFO(this->get_logger(), "Using Dual LiDAR setup");

            // Multi-lidar setup
            // NOTE: AVIA (lidar_type=1) and MID360 (lidar_type=4) support CustomMsg format

            // --- Lidar 1 ---
            if (is_livox_custom_msg_type(p_pre->lidar_type[LIDAR1]))
            {
                RCLCPP_INFO(this->get_logger(), "LiDAR 1: Using Livox CustomMsg format (AVIA/MID360)");
#ifdef USE_LIVOX_DRIVER2
                sub_pcl_livox_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                    lid_topic[LIDAR1], lidar_qos, std::bind(&LaserMappingNode::livox_pcl_cbk, this, std::placeholders::_1));
#else
                RCLCPP_WARN(this->get_logger(),
                            "livox_ros_driver2 has not been built. Please build livox_ros_driver2 or set lidar_type to a supported type.");
#endif
            }
            else
            {
                RCLCPP_INFO(this->get_logger(), "LiDAR 1: Using PointCloud2 format (Velodyne, Ouster, etc.)");
                sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                    lid_topic[LIDAR1], lidar_qos, std::bind(&LaserMappingNode::standard_pcl_cbk, this, std::placeholders::_1));
            }

            // --- Lidar 2 ---
            if (is_livox_custom_msg_type(p_pre->lidar_type[LIDAR2]))
            {
                RCLCPP_INFO(this->get_logger(), "LiDAR 2: Using Livox CustomMsg format (AVIA/MID360)");
#ifdef USE_LIVOX_DRIVER2
                sub_pcl_livox2_ = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(
                    lid_topic[LIDAR2], lidar_qos, std::bind(&LaserMappingNode::livox_pcl_cbk2, this, std::placeholders::_1));
#else
                RCLCPP_WARN(this->get_logger(),
                            "livox_ros_driver2 has not been built. Please build livox_ros_driver2 or set lidar_type2 to a supported type.");
#endif
            }
            else
            {
                RCLCPP_INFO(this->get_logger(), "LiDAR 2: Using PointCloud2 format (Velodyne, Ouster, etc.)");
                sub_pcl_pc2_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                    lid_topic[LIDAR2], lidar_qos, std::bind(&LaserMappingNode::standard_pcl_cbk2, this, std::placeholders::_1));
            }
        }
        sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(imu_topic, imu_qos, std::bind(&LaserMappingNode::imu_cbk, this, std::placeholders::_1));
    }

    void create_publishers()
    {
        // QoS profiles for publishers (issue #41)
        // Point cloud publishers: BestEffort for visualization (can drop under load)
        auto pcl_qos = rclcpp::QoS(rclcpp::KeepLast(20))
            .reliability(rclcpp::ReliabilityPolicy::BestEffort)
            .durability(rclcpp::DurabilityPolicy::Volatile);

        // Odometry/Path: Reliable for navigation consumers that may need every message
        auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(20))
            .reliability(rclcpp::ReliabilityPolicy::Reliable)
            .durability(rclcpp::DurabilityPolicy::Volatile);

        pubLaserCloudFull_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", pcl_qos);
        pubLaserCloudFull_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", pcl_qos);
        pubLaserCloudEffect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", pcl_qos);
        pubLaserCloudMap_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", pcl_qos);
        // Publishers for dual LiDAR visualization
        pubLidar1_colored_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar1_colored", pcl_qos);
        pubLidar2_colored_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar2_colored", pcl_qos);
        pubOdomAftMapped_ = this->create_publisher<nav_msgs::msg::Odometry>("/Odometry", odom_qos);
        pubPath_ = this->create_publisher<nav_msgs::msg::Path>("/path", odom_qos);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    void create_timers_and_services()
    {
        auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 1000.0));  // 1ms
        timer_ = rclcpp::create_timer(this, this->get_clock(), period_ms, std::bind(&LaserMappingNode::timer_callback, this));

        auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));       // 1s
        map_pub_timer_ = rclcpp::create_timer(this, this->get_clock(), map_period_ms, std::bind(&LaserMappingNode::map_publish_callback, this));

        map_save_srv_ = this->create_service<std_srvs::srv::Trigger>("map_save", std::bind(&LaserMappingNode::map_save_callback, this, std::placeholders::_1, std::placeholders::_2));

        RCLCPP_INFO(this->get_logger(), "Node init finished.");
    }

private:
    //*** main functions ***//
    void timer_callback()
    {
        if(sync_packages_multi(Measures))
        {
            if (flg_first_scan)
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                flg_first_scan = false;
                return;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                return;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                static bool init_msg_logged = false;
                if (!init_msg_logged) {
                    RCLCPP_INFO(this->get_logger(), "Initialize the map kdtree");
                    init_msg_logged = true;
                }
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                }
                return;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            

            /*** ICP and iterated Kalman filter update ***/
            if (feats_down_size < 5)
            {
                RCLCPP_WARN(this->get_logger(), "No point, skip this scan!\n");
                return;
            }
            
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /*** Check adaptive mode and switch if needed ***/
            check_adaptive_mode(feats_down_body, effct_feat_num.load(std::memory_order_relaxed));

            /******* Publish odometry *******/
            publish_odometry(pubOdomAftMapped_, tf_broadcaster_);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            if (path_en)                         publish_path(pubPath_);
            if (scan_pub_en)      publish_frame_world(pubLaserCloudFull_);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body_);

            // Store separate LiDAR clouds for visualization
            if (multi_lidar && scan_pub_en) {
                if (current_lidar_num == 1) {
                    // Update LiDAR 1 cloud (keep last L2 cloud for visualization)
                    *last_lidar1_world = *feats_down_world;
                    publish_lidar1_colored(pubLidar1_colored_);
                } else if (current_lidar_num == 2) {
                    // Update LiDAR 2 cloud (keep last L1 cloud for visualization)
                    *last_lidar2_world = *feats_down_world;
                    publish_lidar2_colored(pubLidar2_colored_);
                } else if (current_lidar_num == 0) {
                    // Bundle mode: both clouds are merged, can't separate
                    // Clear both to avoid showing stale individual data
                    last_lidar1_world->clear();
                    last_lidar2_world->clear();
                }
            }

            /*** Debug variables ***/
            if (runtime_pos_log.load(std::memory_order_relaxed))
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
            if (time_log_counter < MAXN) {
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
            } else if (!time_log_overflow_warned) {
                RCLCPP_WARN(this->get_logger(),
                            "time_log_counter overflow (MAXN=%d). Skipping further time log writes.",
                            MAXN);
                time_log_overflow_warned = true;
            }
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                if (fp != nullptr) {
                    dump_lio_state_to_log(fp);
                }
            }
        }
    }

    void map_publish_callback()
    {
        publish_map(pubLaserCloudMap_);
    }

    void map_save_callback(std_srvs::srv::Trigger::Request::ConstSharedPtr req, std_srvs::srv::Trigger::Response::SharedPtr res)
    {
        (void)req;

        if (!pcd_save_en)
        {
            res->success = false;
            res->message = "Map save disabled (pcd_save.pcd_save_en is false).";
            return;
        }

        // Read the destination at call time, not from the constructor copy: the
        // recording orchestrator runs `ros2 param set map_file_path <session>.pcd`
        // just before calling this service so every session gets its own file.
        const string target = this->get_parameter("map_file_path").as_string();
        const size_t point_count = pcl_wait_save->size();

        if (point_count == 0)
        {
            res->success = false;
            res->message = "No accumulated points to save.";
            RCLCPP_WARN(this->get_logger(), "%s", res->message.c_str());
            return;
        }

        // Diezmado opcional antes de escribir: el acumulador guarda feats_undistort
        // en crudo, mucho mas denso que el mapa de 0,2 m que usa el propio EKF.
        // Se filtra en el sitio, de modo que tambien libera memoria del acumulador.
        size_t saved_count = point_count;
        if (pcd_voxel_size > 0.0)
        {
            saved_count = voxel_downsample_map(pcl_wait_save, pcd_voxel_size);
            RCLCPP_INFO(this->get_logger(),
                        "Voxel %.3f m: %zu -> %zu points (-%.1f%%)",
                        pcd_voxel_size, point_count, saved_count,
                        point_count ? 100.0 * (1.0 - double(saved_count) / double(point_count)) : 0.0);
        }

        RCLCPP_INFO(this->get_logger(), "Saving map to %s (%zu points)...", target.c_str(), saved_count);

        int ret = -1;
        try
        {
            pcl::PCDWriter pcd_writer;
            ret = pcd_writer.writeBinary(prepare_pcd_path(target), *pcl_wait_save);
        }
        catch (const std::exception &e)
        {
            ret = -1;
            RCLCPP_ERROR(this->get_logger(), "PCD write threw: %s", e.what());
        }

        if (ret != 0)
        {
            res->success = false;
            res->message = "Failed to write " + target;
            RCLCPP_ERROR(this->get_logger(), "%s", res->message.c_str());
            return;
        }

        // Start the next session from an empty accumulator, otherwise its map
        // would still carry every point from this one. No lock needed: this
        // callback and publish_frame_world both run on the single-threaded
        // executor that rclcpp::spin() installs.
        if (this->get_parameter("pcd_save.reset_after_save").as_bool())
        {
            pcl_wait_save->clear();
        }

        res->success = true;
        res->message = target + " (" + to_string(saved_count) + " points)";
    }

    // Member callback for standard PointCloud2 messages - LiDAR 1
    void standard_pcl_cbk(const sensor_msgs::msg::PointCloud2::UniquePtr msg)
    {
        const int lidar_id = 0;
        double cur_time = get_time_sec(msg->header.stamp);
        double preprocess_start_time = omp_get_wtime();

        // Preprocess point cloud outside lock (CPU-intensive work)
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre->process(msg, ptr, lidar_id);

        // Apply extrinsics: Transform from LiDAR 1 frame to IMU frame
        PointCloudXYZI::Ptr ptr_transformed(new PointCloudXYZI());
        const Eigen::Matrix4f lidar_to_imu = build_lidar_to_imu_transform(Lidar_R_wrt_IMU_1, Lidar_T_wrt_IMU_1);
        pcl::transformPointCloud(*ptr, *ptr_transformed, lidar_to_imu);
        ptr_transformed->header.seq = lidar_id;

        {
            std::lock_guard<std::mutex> lock(mtx_lidar_);
            scan_count[lidar_id]++;

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                        "[LiDAR 1] Received scan #%d, timestamp: %.6f, points: %d",
                        scan_count[lidar_id], cur_time, msg->width * msg->height);

            if (!is_first_lidar[lidar_id] && cur_time < last_timestamp_lidar[lidar_id])
            {
                RCLCPP_WARN(this->get_logger(), "[LiDAR 1] Loop back detected, clearing buffer");
                lidar_buffer.clear();
            }
            if (is_first_lidar[lidar_id])
            {
                RCLCPP_INFO(this->get_logger(), "[LiDAR 1] First scan received!");
                is_first_lidar[lidar_id] = false;
            }

            if (lidar_buffer.size() >= MAX_LIDAR_BUFFER_SIZE) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[LiDAR 1] Buffer full (%zu), dropping oldest scan", lidar_buffer.size());
                lidar_buffer.pop_front();
                time_buffer.pop_front();
            }

            lidar_buffer.push_back(ptr_transformed);
            time_buffer.push_back(cur_time);
            last_timestamp_lidar[lidar_id] = cur_time;
            if (scan_count[lidar_id] < MAXN) {
                s_plot11[scan_count[lidar_id]] = omp_get_wtime() - preprocess_start_time;
            } else if (!s_plot_overflow_warned[lidar_id]) {
                RCLCPP_WARN(this->get_logger(),
                            "[LiDAR %d] preprocess time log overflow (scan_count=%d, MAXN=%d). Skipping further log writes.",
                            lidar_id + 1, scan_count[lidar_id], MAXN);
                s_plot_overflow_warned[lidar_id] = true;
            }
        }
        cv_data_ready_.notify_one();
    }

    // Member callback for standard PointCloud2 messages - LiDAR 2
    void standard_pcl_cbk2(const sensor_msgs::msg::PointCloud2::UniquePtr msg)
    {
        const int lidar_id = 1;
        double cur_time = get_time_sec(msg->header.stamp);
        double preprocess_start_time = omp_get_wtime();

        // Preprocess point cloud outside lock (CPU-intensive work)
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre->process(msg, ptr, lidar_id);

        // Apply extrinsics: Transform from LiDAR 2 frame to IMU frame
        PointCloudXYZI::Ptr ptr_transformed(new PointCloudXYZI());
        const Eigen::Matrix4f lidar_to_imu = build_lidar_to_imu_transform(Lidar_R_wrt_IMU_2, Lidar_T_wrt_IMU_2);
        pcl::transformPointCloud(*ptr, *ptr_transformed, lidar_to_imu);
        ptr_transformed->header.seq = lidar_id;

        {
            std::lock_guard<std::mutex> lock(mtx_lidar_);
            scan_count[lidar_id]++;

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                        "[LiDAR 2] Received scan #%d, timestamp: %.6f, points: %d",
                        scan_count[lidar_id], cur_time, msg->width * msg->height);

            if (!is_first_lidar[lidar_id] && cur_time < last_timestamp_lidar[lidar_id])
            {
                RCLCPP_WARN(this->get_logger(), "[LiDAR 2] Loop back detected, clearing buffer");
                lidar_buffer.clear();
            }
            if (is_first_lidar[lidar_id])
            {
                RCLCPP_INFO(this->get_logger(), "[LiDAR 2] First scan received!");
                is_first_lidar[lidar_id] = false;
            }

            if (lidar_buffer.size() >= MAX_LIDAR_BUFFER_SIZE) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[LiDAR 2] Buffer full (%zu), dropping oldest scan", lidar_buffer.size());
                lidar_buffer.pop_front();
                time_buffer.pop_front();
            }

            lidar_buffer.push_back(ptr_transformed);
            time_buffer.push_back(cur_time);
            last_timestamp_lidar[lidar_id] = cur_time;
            if (scan_count[lidar_id] < MAXN) {
                s_plot11[scan_count[lidar_id]] = omp_get_wtime() - preprocess_start_time;
            } else if (!s_plot_overflow_warned[lidar_id]) {
                RCLCPP_WARN(this->get_logger(),
                            "[LiDAR %d] preprocess time log overflow (scan_count=%d, MAXN=%d). Skipping further log writes.",
                            lidar_id + 1, scan_count[lidar_id], MAXN);
                s_plot_overflow_warned[lidar_id] = true;
            }
        }
        cv_data_ready_.notify_one();
    }

#ifdef USE_LIVOX_DRIVER2
    // Member callback for Livox CustomMsg - LiDAR 1
    void livox_pcl_cbk(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg)
    {
        const int lidar_id = 0;
        double cur_time = get_time_sec(msg->header.stamp);
        double preprocess_start_time = omp_get_wtime();

        // Preprocess point cloud outside lock (CPU-intensive work)
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre->process(msg, ptr, lidar_id);

        // Apply extrinsics: Transform from LiDAR 1 frame to IMU frame
        PointCloudXYZI::Ptr ptr_transformed(new PointCloudXYZI());
        const Eigen::Matrix4f lidar_to_imu = build_lidar_to_imu_transform(Lidar_R_wrt_IMU_1, Lidar_T_wrt_IMU_1);
        pcl::transformPointCloud(*ptr, *ptr_transformed, lidar_to_imu);
        ptr_transformed->header.seq = lidar_id;

        {
            std::scoped_lock lock(mtx_lidar_, mtx_imu_);
            scan_count[lidar_id]++;

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                        "[LiDAR 1 Livox] Received scan #%d, timestamp: %.6f",
                        scan_count[lidar_id], cur_time);

            if (!is_first_lidar[lidar_id] && cur_time < last_timestamp_lidar[lidar_id])
            {
                RCLCPP_WARN(this->get_logger(), "[LiDAR 1] Loop back detected, clearing buffer");
                lidar_buffer.clear();
            }
            if(is_first_lidar[lidar_id])
            {
                RCLCPP_INFO(this->get_logger(), "[LiDAR 1 Livox] First scan received!");
                is_first_lidar[lidar_id] = false;
            }
            last_timestamp_lidar[lidar_id] = cur_time;

            if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar[lidar_id]) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
            {
                printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar[lidar_id]);
            }

            if (time_sync_en && !timediff_set_flg && abs(last_timestamp_lidar[lidar_id] - last_timestamp_imu) > 1 && !imu_buffer.empty())
            {
                timediff_set_flg = true;
                timediff_lidar_wrt_imu = last_timestamp_lidar[lidar_id] + 0.1 - last_timestamp_imu;
                printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu);
            }

            if (lidar_buffer.size() >= MAX_LIDAR_BUFFER_SIZE) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[LiDAR 1 Livox] Buffer full (%zu), dropping oldest scan", lidar_buffer.size());
                lidar_buffer.pop_front();
                time_buffer.pop_front();
            }

            lidar_buffer.push_back(ptr_transformed);
            time_buffer.push_back(last_timestamp_lidar[lidar_id]);

            if (scan_count[lidar_id] < MAXN) {
                s_plot11[scan_count[lidar_id]] = omp_get_wtime() - preprocess_start_time;
            } else if (!s_plot_overflow_warned[lidar_id]) {
                RCLCPP_WARN(this->get_logger(),
                            "[LiDAR %d] preprocess time log overflow (scan_count=%d, MAXN=%d). Skipping further log writes.",
                            lidar_id + 1, scan_count[lidar_id], MAXN);
                s_plot_overflow_warned[lidar_id] = true;
            }
        }
        cv_data_ready_.notify_one();
    }

    // Member callback for Livox CustomMsg - LiDAR 2
    void livox_pcl_cbk2(const livox_ros_driver2::msg::CustomMsg::UniquePtr msg)
    {
        const int lidar_id = 1;
        double cur_time = get_time_sec(msg->header.stamp);
        double preprocess_start_time = omp_get_wtime();

        // Preprocess point cloud outside lock (CPU-intensive work)
        PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
        p_pre->process(msg, ptr, lidar_id);

        // Apply extrinsics: Transform from LiDAR 2 frame to IMU frame
        PointCloudXYZI::Ptr ptr_transformed(new PointCloudXYZI());
        const Eigen::Matrix4f lidar_to_imu = build_lidar_to_imu_transform(Lidar_R_wrt_IMU_2, Lidar_T_wrt_IMU_2);
        pcl::transformPointCloud(*ptr, *ptr_transformed, lidar_to_imu);
        ptr_transformed->header.seq = lidar_id;

        {
            std::scoped_lock lock(mtx_lidar_, mtx_imu_);
            scan_count[lidar_id]++;

            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000,
                        "[LiDAR 2 Livox] Received scan #%d, timestamp: %.6f",
                        scan_count[lidar_id], cur_time);

            if (!is_first_lidar[lidar_id] && cur_time < last_timestamp_lidar[lidar_id])
            {
                RCLCPP_WARN(this->get_logger(), "[LiDAR 2] Loop back detected, clearing buffer");
                lidar_buffer.clear();
            }
            if(is_first_lidar[lidar_id])
            {
                RCLCPP_INFO(this->get_logger(), "[LiDAR 2 Livox] First scan received!");
                is_first_lidar[lidar_id] = false;
            }
            last_timestamp_lidar[lidar_id] = cur_time;

            if (!time_sync_en && abs(last_timestamp_imu - last_timestamp_lidar[lidar_id]) > 10.0 && !imu_buffer.empty() && !lidar_buffer.empty() )
            {
                printf("IMU and LiDAR 2 not Synced, IMU time: %lf, lidar header time: %lf \n",last_timestamp_imu, last_timestamp_lidar[lidar_id]);
            }

            if (lidar_buffer.size() >= MAX_LIDAR_BUFFER_SIZE) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[LiDAR 2 Livox] Buffer full (%zu), dropping oldest scan", lidar_buffer.size());
                lidar_buffer.pop_front();
                time_buffer.pop_front();
            }

            lidar_buffer.push_back(ptr_transformed);
            time_buffer.push_back(last_timestamp_lidar[lidar_id]);

            if (scan_count[lidar_id] < MAXN) {
                s_plot11[scan_count[lidar_id]] = omp_get_wtime() - preprocess_start_time;
            } else if (!s_plot_overflow_warned[lidar_id]) {
                RCLCPP_WARN(this->get_logger(),
                            "[LiDAR %d] preprocess time log overflow (scan_count=%d, MAXN=%d). Skipping further log writes.",
                            lidar_id + 1, scan_count[lidar_id], MAXN);
                s_plot_overflow_warned[lidar_id] = true;
            }
        }
        cv_data_ready_.notify_one();
    }
#endif

    // Member callback for IMU messages
    void imu_cbk(const sensor_msgs::msg::Imu::UniquePtr msg_in)
    {
        publish_count++;
        sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));

        // Apply IMU transformation if enabled
        if (imu_transform_enabled)
        {
            Eigen::Vector3d acc(msg_in->linear_acceleration.x * imu_acc_scale,
                               msg_in->linear_acceleration.y * imu_acc_scale,
                               msg_in->linear_acceleration.z * imu_acc_scale);
            Eigen::Vector3d acc_t = imu_R_transform * acc;
            msg->linear_acceleration.x = acc_t.x();
            msg->linear_acceleration.y = acc_t.y();
            msg->linear_acceleration.z = acc_t.z();

            Eigen::Vector3d gyro(msg_in->angular_velocity.x,
                                msg_in->angular_velocity.y,
                                msg_in->angular_velocity.z);
            Eigen::Vector3d gyro_t = imu_R_transform * gyro;
            msg->angular_velocity.x = gyro_t.x();
            msg->angular_velocity.y = gyro_t.y();
            msg->angular_velocity.z = gyro_t.z();

            if (imu_transform_debug && (++imu_debug_counter % 200 == 0))
            {
                double acc_raw_mag = std::sqrt(msg_in->linear_acceleration.x * msg_in->linear_acceleration.x +
                                               msg_in->linear_acceleration.y * msg_in->linear_acceleration.y +
                                               msg_in->linear_acceleration.z * msg_in->linear_acceleration.z);
                double acc_t_mag = acc_t.norm();

                std::cout << "\n[IMU Transform Debug] ----------------------------------------" << std::endl;
                std::cout << "  RAW  Acc: [" << std::fixed << std::setprecision(4)
                          << msg_in->linear_acceleration.x << ", "
                          << msg_in->linear_acceleration.y << ", "
                          << msg_in->linear_acceleration.z << "] mag=" << acc_raw_mag << " (g units)" << std::endl;
                std::cout << "  XFRM Acc: [" << acc_t.x() << ", " << acc_t.y() << ", " << acc_t.z()
                          << "] mag=" << acc_t_mag << " (after scale=" << imu_acc_scale << ")" << std::endl;
                std::cout << "  RAW  Gyr: [" << msg_in->angular_velocity.x << ", "
                          << msg_in->angular_velocity.y << ", "
                          << msg_in->angular_velocity.z << "] rad/s" << std::endl;
                std::cout << "  XFRM Gyr: [" << gyro_t.x() << ", " << gyro_t.y() << ", " << gyro_t.z()
                          << "] rad/s" << std::endl;

                std::string grav_axis_raw = "?", grav_axis_xfrm = "?";
                if (std::abs(msg_in->linear_acceleration.x) > 0.8) grav_axis_raw = (msg_in->linear_acceleration.x > 0) ? "+X" : "-X";
                else if (std::abs(msg_in->linear_acceleration.y) > 0.8) grav_axis_raw = (msg_in->linear_acceleration.y > 0) ? "+Y" : "-Y";
                else if (std::abs(msg_in->linear_acceleration.z) > 0.8) grav_axis_raw = (msg_in->linear_acceleration.z > 0) ? "+Z" : "-Z";

                if (std::abs(acc_t.x()) > 0.8 * acc_t_mag) grav_axis_xfrm = (acc_t.x() > 0) ? "+X" : "-X";
                else if (std::abs(acc_t.y()) > 0.8 * acc_t_mag) grav_axis_xfrm = (acc_t.y() > 0) ? "+Y" : "-Y";
                else if (std::abs(acc_t.z()) > 0.8 * acc_t_mag) grav_axis_xfrm = (acc_t.z() > 0) ? "+Z" : "-Z";

                std::cout << "  Gravity: RAW=" << grav_axis_raw << " → TRANSFORMED=" << grav_axis_xfrm
                          << " (expect +Y → +Z)" << std::endl;
                std::cout << "-----------------------------------------------------------\n" << std::endl;
            }
        }

        msg->header.stamp = get_ros_time(get_time_sec(msg_in->header.stamp) - time_diff_lidar_to_imu);
        if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
        {
            msg->header.stamp = rclcpp::Time(timediff_lidar_wrt_imu + get_time_sec(msg_in->header.stamp));
        }

        double timestamp = get_time_sec(msg->header.stamp);

        {
            std::lock_guard<std::mutex> lock(mtx_imu_);

            if (timestamp < last_timestamp_imu)
            {
                std::cerr << "imu loop back, clear buffer" << std::endl;
                imu_buffer.clear();
            }

            if (imu_buffer.size() >= MAX_IMU_BUFFER_SIZE) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                    "[IMU] Buffer full (%zu), dropping oldest samples", imu_buffer.size());
                size_t to_drop = imu_buffer.size() / 10;
                for (size_t i = 0; i < to_drop && !imu_buffer.empty(); i++) {
                    imu_buffer.pop_front();
                }
            }

            last_timestamp_imu = timestamp;
            imu_buffer.push_back(msg);
        }
        cv_data_ready_.notify_one();
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudFull_body_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudEffect_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLaserCloudMap_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLidar1_colored_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pubLidar2_colored_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pubOdomAftMapped_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pubPath_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc2_;
    #ifdef USE_LIVOX_DRIVER2
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox_;
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr sub_pcl_livox2_;
    #endif

    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr map_pub_timer_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;

    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    double epsi[23] = {0.001};

    FILE *fp = nullptr;
    ofstream fout_pre, fout_out, fout_dbg;
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    signal(SIGINT, SigHandle);

    rclcpp::spin(std::make_shared<LaserMappingNode>());

    if (rclcpp::ok())
        rclcpp::shutdown();
    
    /**************** save trajectory ****************/
    if(traj_save_en){
        save_trajectory(traj_file_path);
        std::cout << "Save FAST-LIO2 trajectory !!" << std::endl;  
    }

    /**************** save map ****************/
    /* Make sure you have enough memories to save the map */
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string timestamped_name = generate_timestamp_filename(pcd_file_name);
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + timestamped_name);
        pcl::PCDWriter pcd_writer;
        if (pcd_voxel_size > 0.0)
        {
            const size_t before = pcl_wait_save->size();
            const size_t after  = voxel_downsample_map(pcl_wait_save, pcd_voxel_size);
            cout << "Voxel " << pcd_voxel_size << " m: " << before << " -> " << after << " points" << endl;
        }
        cout << "Map saved to " << all_points_dir << " (" << pcl_wait_save->size() << " points)" << endl;
        pcd_writer.writeBinary(prepare_pcd_path(all_points_dir), *pcl_wait_save);
    }

    /**************** save runtime log ****************/
    if (runtime_pos_log.load(std::memory_order_relaxed))
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
