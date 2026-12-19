// ROS2 (rclcpp) port of the dynamic obstacle detector/predictor.
// Detects and tracks multiple simultaneous dynamic obstacles from the
// ground-segmented obstacle point cloud (/ground_segmentation/obstacle_points)
// using per-object alpha-beta filters (position+velocity) and
// constant-velocity predictions.
//
// Whether a track counts as MOVING is decided by whether the ground it
// covered a moment ago has since cleared -- not by how fast its centroid
// appears to travel. Only part of a long structure is visible at a time, so
// the visible slice of a fence really does slide metres along it as the
// robot drives past, giving textbook moving-object velocity and displacement
// statistics for something that never moved. Asking what is still standing
// there cannot be fooled that way, and cut false predictions by ~90% on the
// jk0009 and pivo0001 recordings. Publishes /detected_obstacle_pose and
// /predicted_obstacle_path for the single closest ("primary") track only,
// for backward compatibility with robot_motion_predictor (not yet updated
// to consume multiple tracks); /predicted_obstacle_markers,
// /predicted_obstacle_velocity_marker and /predicted_obstacle_debug_segment
// are MarkerArrays covering every currently tracked object.

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/point32.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <vector>
#include <string>
#include <cmath>
#include <limits>
#include <algorithm>
#include <memory>
#include <unordered_map>
#include <unordered_set>
#include <cstdint>
#include <deque>

// Simple union-find used to merge points into Euclidean-connected clusters
// (see buildSegments) -- independent of any angular ordering.
struct DisjointSet
{
    std::vector<int> parent;
    explicit DisjointSet(int n) : parent(n) { for (int i = 0; i < n; ++i) parent[i] = i; }
    int find(int x) { while (parent[x] != x) { parent[x] = parent[parent[x]]; x = parent[x]; } return x; }
    void unite(int a, int b) { a = find(a); b = find(b); if (a != b) parent[a] = b; }
};

struct ScanPoint
{
    double x_laser;
    double y_laser;
    // Same point in the output (odom) frame. Filled once per cycle from a
    // single TF lookup rather than a per-point transform.
    double x_world;
    double y_world;
    double range;
    double angle;
    int index;
    double z{0.0};   // height above the output frame's ground (z = 0)
};

struct Point2D
{
    double x;
    double y;
};

struct Segment
{
    std::vector<ScanPoint> points;
    double mean_range;
    double mean_angle;
    // True spatial size, from the cluster's own principal axes: extent is
    // the span along the dominant direction, thickness the span across it.
    // The old measure (chord between the angularly-first and -last point)
    // collapses to nearly zero for anything oriented radially away from the
    // sensor, so a 6 m fence pointing away from the robot measured as
    // "narrow" and sailed through the size filter.
    double extent;
    double thickness;
    double z_min{0.0};
    double z_max{0.0};
    bool person_like{false};
};

// One position sample in the odom frame, used to judge motion over a time
// window rather than from a single frame-to-frame difference.
struct MotionSample
{
    rclcpp::Time stamp;
    Point2D pos;
};

// Planar (z = 0) rigid transform, applied to a whole cloud from a single TF
// lookup instead of transforming points one at a time.
struct PlanarTransform
{
    double r00{1.0}, r01{0.0}, r10{0.0}, r11{1.0};
    double tx{0.0}, ty{0.0};
    double tz{0.0};   // height of the source frame origin in the target frame

    Point2D apply(double x, double y) const
    {
        return {r00 * x + r01 * y + tx, r10 * x + r11 * y + ty};
    }
};

// A subsample of the ground a track's cluster covered at one instant, kept
// in the odom frame so it can be revisited later to ask whether the object
// is still standing there.
struct Footprint
{
    rclcpp::Time stamp;
    std::vector<Point2D> pts;
    Point2D center;   // track position when the footprint was taken
};

// What a track's recent position history says about whether it is really
// travelling, as opposed to sitting still and jittering.
struct MotionEvidence
{
    bool valid{false};
    double vx{0.0};
    double vy{0.0};
    double speed{0.0};
    double net_disp{0.0};    // straight-line start -> end over the window
    double path_len{0.0};    // summed per-sample motion over the window
    double straightness{0.0};// net_disp / path_len: ~1 travelling, ~0 jitter
    double span{0.0};        // seconds actually covered by the history
};

struct Track
{
    int id{0};
    Point2D position{0.0, 0.0};
    double vx{0.0};
    double vy{0.0};
    rclcpp::Time last_stamp{0, 0, RCL_ROS_TIME};
    double last_range{0.0};
    bool matched_this_cycle{false};
    bool pending_dead_reckon{false};
    Point2D dead_reckon_origin{0.0, 0.0};
    // Recent odom-frame positions, trimmed to motion_window_ seconds.
    std::deque<MotionSample> motion_history;
    // Size of the most recently associated cluster, so an object that grows
    // into infrastructure-sized geometry can be dropped as a mover.
    double last_extent{0.0};
    std::size_t last_points{0};
    // Where this object's cluster sat over the last couple of seconds, and
    // how much of the oldest of those footprints is still occupied now.
    std::deque<Footprint> footprints;
    double persistence{1.0};
    bool has_persistence{false};
    int persistence_samples{0};
    // How far back the footprint behind the current verdict reaches. A
    // verdict from a short lookback is only trusted when it is emphatic.
    double persistence_age{0.0};
    int static_evidence{0};
    // Whether this object has been shown to be part of the scenery. Latched
    // rather than re-decided every cycle: what a thing IS does not flicker,
    // and a per-cycle test leaks a prediction on every noisy dip.
    bool confirmed_static{false};
    // Hysteresis on the published moving/static verdict (see dynamic_confirm_cycles).
    int dyn_streak{0};
    int nondyn_streak{0};
    bool dyn_confirmed{false};
    double last_vx{0.0};
    double last_vy{0.0};
    // Person classification: matched frames, how many looked like a person,
    // and the latched verdict.
    int seen_frames{0};
    int person_hits{0};
    bool is_person{false};
    bool has_moved{false};   // was published as moving at least once
    Point2D last_measurement{0.0, 0.0};   // world position of the last associated cluster
    uint32_t recent_like{0};   // bit history of person-shaped matches, newest in bit 0
    // Latest window statistics, computed once per cycle and reused by both
    // the classifier and the diagnostic markers.
    MotionEvidence evidence;
};

class DynamicObstaclePredictor : public rclcpp::Node
{
public:
    DynamicObstaclePredictor()
        : rclcpp::Node("dynamic_obstacle_predictor")
    {
        tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        loadParams();
        setupIO();
        RCLCPP_INFO(get_logger(),
                    "dynamic_obstacle_predictor started (obstacle_cloud=%s frame=%s, max_tracks=%d)",
                    obstacle_cloud_topic_.c_str(), output_frame_.c_str(), max_tracks_);
    }

private:
    rclcpp::Time zeroTime() const
    {
        return rclcpp::Time(0, 0, RCL_ROS_TIME);
    }

    static bool isZero(const rclcpp::Time& t)
    {
        return t.nanoseconds() == 0;
    }

    void loadParams()
    {
        obstacle_cloud_topic_ = declare_parameter<std::string>(
            "obstacle_cloud_topic", "/ground_segmentation/obstacle_points");
        output_frame_ = declare_parameter<std::string>("output_frame", "odom");

        prediction_time_ = declare_parameter<double>("prediction_time", 1.0);
        prediction_dt_ = declare_parameter<double>("prediction_dt", 0.1);
        alpha_gain_ = declare_parameter<double>("alpha_gain", 0.65);
        beta_gain_ = declare_parameter<double>("beta_gain", 0.20);
        max_speed_ = declare_parameter<double>("max_speed", 2.0);
        track_timeout_ = declare_parameter<double>("track_timeout", 0.8);
        lost_track_prediction_time_ = declare_parameter<double>("lost_track_prediction_time", 1.0);
        min_dynamic_speed_ = declare_parameter<double>("min_dynamic_speed", 0.35);

        // How the footprint (still-there?) test is run and judged.
        occupancy_match_radius_ = declare_parameter<double>("occupancy_match_radius", 0.20);
        occupancy_support_count_ = declare_parameter<int>("occupancy_support_count", 3);
        // Footprint points that are no longer occupied only prove the object left if
        // the sensor can actually see that spot now. A spot hidden behind something
        // nearer (a door frame, a corner, a person walking past a wall) says nothing,
        // yet used to count as "cleared" and turned occluded walls into movers.
        persistence_occlusion_aware_ =
            declare_parameter<bool>("persistence_occlusion_aware", true);
        // Background subtraction: odom-frame cells that have been occupied for a
        // while (walls, door frames, furniture) are dropped before clustering, so a
        // person walking past them or through a door forms a cluster of their own
        // instead of merging into the structure. A cell leaves the background once
        // the sensor sees through it (a return farther away at that azimuth) or it
        // has not been hit for background_forget seconds.
        background_subtraction_ = declare_parameter<bool>("background_subtraction", true);
        bg_cell_ = declare_parameter<double>("background_cell", 0.10);
        bg_min_time_ = declare_parameter<double>("background_min_time", 2.0);
        bg_min_hits_ = declare_parameter<int>("background_min_hits", 12);
        bg_forget_ = declare_parameter<double>("background_forget", 10.0);
        bg_free_margin_ = declare_parameter<double>("background_free_margin", 0.30);
        bg_occupied_cells_ = declare_parameter<int>("background_occupied_cells", 1);
        // A track is published as moving only after this many consecutive moving
        // verdicts (false movers are 0.1-0.9 s blips) and stays published through
        // up to dynamic_hold_cycles non-moving ones (a real walker's verdict
        // flickers). 1 / 0 = no hysteresis.
        dynamic_confirm_cycles_ = declare_parameter<int>("dynamic_confirm_cycles", 4);
        dynamic_hold_cycles_ = declare_parameter<int>("dynamic_hold_cycles", 5);
        // A walker covers ground in a fairly straight line and is a cluster of
        // dozens of points; jittering wall edges and sparse far blobs are not.
        dynamic_min_disp_ = declare_parameter<double>("dynamic_min_disp", 0.0);
        dynamic_min_straightness_ = declare_parameter<double>("dynamic_min_straightness", 0.0);
        dynamic_min_points_ = declare_parameter<int>("dynamic_min_points", 40);
        // Far away the clusters are sparse and wall slices / ground misreads beyond
        // gaps slide with the robot; a person to follow or avoid is closer.
        dynamic_max_range_ = declare_parameter<double>("dynamic_max_range", 6.0);
        persistence_debug_ = declare_parameter<bool>("persistence_debug", false);
        occlusion_margin_ = declare_parameter<double>("occlusion_margin", 0.25);
        occlusion_bin_ = declare_parameter<double>("occlusion_bin_deg", 0.5) * M_PI / 180.0;
        occlusion_halfwidth_bins_ = std::max(0, static_cast<int>(std::ceil(
            declare_parameter<double>("occlusion_halfwidth_deg", 0.75) * M_PI / 180.0 / occlusion_bin_)));
        persistence_delay_ = declare_parameter<double>("persistence_delay", 1.5);
        persistence_fast_delay_ = declare_parameter<double>("persistence_fast_delay", 0.7);
        persistence_keep_extra_ = declare_parameter<double>("persistence_keep_extra", 0.5);
        // Judge against the footprint the object left when it was at least this far
        // from where it is now (0 = fixed time lookback only). A slow walker moves
        // less than its own width plus occupancy_match_radius in persistence_delay,
        // so its old footprint is still "occupied" by itself and it never qualifies.
        persistence_min_shift_ = declare_parameter<double>("persistence_min_shift", 0.7);
        persistence_max_lookback_ = declare_parameter<double>("persistence_max_lookback", 3.0);
        persistence_min_points_ = declare_parameter<int>("persistence_min_points", 5);
        persistence_smoothing_ = declare_parameter<double>("persistence_smoothing", 0.35);
        footprint_points_ = declare_parameter<int>("footprint_points", 24);
        max_persistence_ = declare_parameter<double>("max_persistence", 0.3);
        moving_persistence_ = declare_parameter<double>("moving_persistence", 0.2);
        static_confirm_persistence_ =
            declare_parameter<double>("static_confirm_persistence", 0.45);
        static_confirm_samples_ = declare_parameter<int>("static_confirm_samples", 2);

        motion_window_ = declare_parameter<double>("motion_window", 2.0);
        min_motion_window_ = declare_parameter<double>("min_motion_window", 0.6);
        // How long a motion verdict stays usable after the last measurement.
        // Deliberately NOT the regression window: shortening that one to cut
        // the heading lag would otherwise also make a briefly occluded mover
        // lose its prediction, which has nothing to do with lag.
        motion_staleness_ = declare_parameter<double>("motion_staleness", 3.0);


        point_spacing_ = declare_parameter<double>("point_spacing", 0.05);
        corridor_radius_ = declare_parameter<double>("corridor_radius", 0.18);
        object_half_extent_ = declare_parameter<double>("object_half_extent", 0.18);
        center_side_hysteresis_ = declare_parameter<double>("center_side_hysteresis", 0.5);
        z_height_ = declare_parameter<double>("z_height", 0.10);

        scan_range_min_use_ = declare_parameter<double>("scan_range_min_use", 0.10);
        scan_range_max_use_ = declare_parameter<double>("scan_range_max_use", 8.00);
        segment_jump_distance_ = declare_parameter<double>("segment_jump_distance", 0.30);
        segment_min_points_ = declare_parameter<int>("segment_min_points", 2);
        segment_max_points_ = declare_parameter<int>("segment_max_points", 120);
        segment_min_width_ = declare_parameter<double>("segment_min_width", 0.03);
        segment_max_width_ = declare_parameter<double>("segment_max_width", 2.00);

        use_angle_roi_ = declare_parameter<bool>("use_angle_roi", false);
        angle_min_roi_ = declare_parameter<double>("angle_min_roi", -1.57);
        angle_max_roi_ = declare_parameter<double>("angle_max_roi", 1.57);
        use_range_roi_ = declare_parameter<bool>("use_range_roi", false);
        range_min_roi_ = declare_parameter<double>("range_min_roi", 0.20);
        range_max_roi_ = declare_parameter<double>("range_max_roi", 8.00);

        initial_expected_angle_ = declare_parameter<double>("initial_expected_angle", 0.0);
        initial_expected_range_ = declare_parameter<double>("initial_expected_range", 2.0);
        max_association_distance_ = declare_parameter<double>("max_association_distance", 1.5);
        publish_debug_segment_ = declare_parameter<bool>("publish_debug_segment", true);
        // TF <agent_tf_prefix><id> for every moving track, yaw = heading of its velocity
        // (input of the social_nav2 costmap layers)
        publish_agent_tf_ = declare_parameter<bool>("publish_agent_tf", true);
        agent_tf_prefix_ = declare_parameter<std::string>("agent_tf_prefix", "agent_");
        // TF agent_<id> only while the track was actually measured this recently;
        // a dead-reckoned position runs straight on while a person turns through a
        // door, and consumers (follower, social layer) would chase that.
        agent_tf_max_unmatched_ = declare_parameter<double>("agent_tf_max_unmatched", 0.3);
        agent_tf_use_measurement_ = declare_parameter<bool>("agent_tf_use_measurement", true);

        // Person classification from the 3D shape of a cluster. A track that
        // repeatedly looks like a person is kept and published as one whether
        // it moves or not, survives longer occlusions, is never handed a
        // non-person cluster (no ID jumps onto a wall) and the ground under it
        // never turns into background.
        person_classification_ = declare_parameter<bool>("person_classification", true);
        person_min_extent_ = declare_parameter<double>("person_min_extent", 0.15);
        person_max_extent_ = declare_parameter<double>("person_max_extent", 0.9);
        // a body seen from one side is a curved arc; a wall slice is flat
        person_min_thickness_ = declare_parameter<double>("person_min_thickness", 0.15);
        person_max_bottom_ = declare_parameter<double>("person_max_bottom", 0.5);
        person_top_cap_ = declare_parameter<double>("person_top_cap", 1.2);
        person_top_margin_ = declare_parameter<double>("person_top_margin", 0.25);
        person_max_top_ = declare_parameter<double>("person_max_top", 2.3);
        person_sensor_height_ = declare_parameter<double>("person_sensor_height", 0.44);
        person_upper_fov_ = declare_parameter<double>("person_upper_fov_deg", 15.0) * M_PI / 180.0;
        person_min_points_ = declare_parameter<int>("person_min_points", 30);
        person_confirm_hits_ = declare_parameter<int>("person_confirm_hits", 3);
        person_confirm_ratio_ = declare_parameter<double>("person_confirm_ratio", 0.5);
        person_track_timeout_ = declare_parameter<double>("person_track_timeout", 3.0);
        person_gate_growth_ = declare_parameter<double>("person_gate_growth", 1.0);
        person_bg_exclusion_ = declare_parameter<double>("person_bg_exclusion", 0.5);
        // a person track may still take a cluster that is not person-shaped (a body
        // brushing a door frame) as long as it is not wall-sized
        person_assoc_max_extent_ = declare_parameter<double>("person_assoc_max_extent", 1.2);
        // ...but only without a gap (matched in the previous cycle) and close to the
        // prediction; after an occlusion the next cluster has to look like a person
        person_assoc_continuity_ = declare_parameter<double>("person_assoc_continuity", 0.15);
        person_assoc_nonperson_gate_ = declare_parameter<double>("person_assoc_nonperson_gate", 0.6);
        // a person that is not moving is published only while most of its recent
        // clusters were person-shaped (a track stuck on a door frame is not)
        person_static_min_like_ = declare_parameter<int>("person_static_min_like", 5);
        max_tracks_ = declare_parameter<int>("max_tracks", 5);
    }

    void setupIO()
    {
        rclcpp::QoS qos(rclcpp::KeepLast(1));
        obstacle_cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            obstacle_cloud_topic_, rclcpp::SensorDataQoS(),
            std::bind(&DynamicObstaclePredictor::cloudCallback, this, std::placeholders::_1));

        detected_pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/detected_obstacle_pose", qos);
        predicted_path_pub_ = create_publisher<nav_msgs::msg::Path>("/predicted_obstacle_path", qos);
        predicted_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud>("/predicted_obstacle_cloud", qos);
        predicted_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/predicted_obstacle_markers", qos);
        debug_segment_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/predicted_obstacle_debug_segment", qos);
        velocity_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/predicted_obstacle_velocity_marker", qos);
        raw_segments_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/predicted_obstacle_raw_segments", qos);
    }

    // ---- track management -------------------------------------------

    Track& spawnTrack(const Point2D& p, const rclcpp::Time& stamp)
    {
        Track t;
        t.id = next_track_id_++;
        t.position = p;
        t.vx = 0.0;
        t.vy = 0.0;
        t.last_stamp = stamp;
        tracks_.push_back(t);
        return tracks_.back();
    }

    void reinitTrackInPlace(Track& t, const Point2D& p, const rclcpp::Time& stamp)
    {
        t.position = p;
        t.vx = 0.0;
        t.vy = 0.0;
        t.last_stamp = stamp;
        // A re-init means the association was too stale to trust as the same
        // object; carrying the old positions over would fabricate a huge
        // displacement across the gap.
        t.motion_history.clear();
    }

    void updateTrack(Track& t, const Point2D& measurement, double dt)
    {
        Point2D predicted;
        predicted.x = t.position.x + t.vx * dt;
        predicted.y = t.position.y + t.vy * dt;

        const double rx = measurement.x - predicted.x;
        const double ry = measurement.y - predicted.y;

        t.position.x = predicted.x + alpha_gain_ * rx;
        t.position.y = predicted.y + alpha_gain_ * ry;

        if (dt > 1e-4)
        {
            t.vx += (beta_gain_ / dt) * rx;
            t.vy += (beta_gain_ / dt) * ry;
        }

        t.vx = clamp(t.vx, -max_speed_, max_speed_);
        t.vy = clamp(t.vy, -max_speed_, max_speed_);
    }

    // ---- velocity helpers -------------------------------------------

    double speedNorm(double vx, double vy) const
    {
        return std::sqrt(vx * vx + vy * vy);
    }



    Point2D predictTrackPosition(const Track& t, const rclcpp::Time& stamp) const
    {
        Point2D p = t.position;
        const double dt = std::max(0.0, (stamp - t.last_stamp).seconds());
        p.x += t.vx * dt;
        p.y += t.vy * dt;
        return p;
    }

    // ---- occupancy: is this ground still covered? ---------------------

    static int32_t cellIndexFor(double v, double cell)
    {
        return static_cast<int32_t>(std::floor(v / cell));
    }

    static int64_t cellKeyFor(int32_t cx, int32_t cy)
    {
        return (static_cast<int64_t>(cx) << 32) | static_cast<uint32_t>(cy);
    }

    // Ask the question that actually separates a pedestrian from a hedge:
    // is the ground the object covered a second or two ago now EMPTY? A
    // mover has left, so its old footprint clears. A fence has not moved an
    // inch, so its footprint stays occupied no matter how its visible slice
    // slid along it or how noisy its centroid looked. Unlike the arrival
    // test (is it standing where nothing was?), this cannot be fooled by
    // the scattered background clutter an outdoor scene leaves everywhere.
    void updatePersistence(Track& t, int seg_idx, const rclcpp::Time& stamp)
    {
        if (t.footprints.empty()) return;

        // The oldest footprint still held gives the longest lookback and so
        // the most decisive answer; the deque is trimmed to roughly
        // persistence_delay_, so it matures to that on its own. Judging from
        // a shorter lookback early on keeps a genuine mover from being
        // invisible for the whole delay -- the caller simply demands
        // stronger clearance from a young verdict.
        const Footprint* ref = &t.footprints.front();
        if (persistence_min_shift_ > 0.0)
        {
            // newest footprint old enough that lies far enough behind the object
            for (auto it = t.footprints.rbegin(); it != t.footprints.rend(); ++it)
            {
                if ((stamp - it->stamp).seconds() < persistence_fast_delay_) continue;
                if (distWorld(it->center, t.position) >= persistence_min_shift_)
                {
                    ref = &*it;
                    break;
                }
            }
        }
        const Footprint& oldest = *ref;
        const double age = (stamp - oldest.stamp).seconds();
        if (age < persistence_fast_delay_) return;

        std::size_t visible = 0, still = 0, still_bg = 0, occluded = 0;
        for (const auto& p : oldest.pts)
        {
            // Absence out of range proves nothing, so only judge ground the
            // sensor can currently see.
            const Point2D local = world_to_sensor_.apply(p.x, p.y);
            const double range = std::hypot(local.x, local.y);
            if (range > scan_range_max_use_) continue;
            const bool occupied = currentCloudOccupied(p);
            if (!occupied && persistence_occlusion_aware_ &&
                occludedFromSensor(range, std::atan2(local.y, local.x), seg_idx))
            {
                ++occluded;
                continue;
            }
            ++visible;
            if (occupied) ++still;
            if (occupied && background_subtraction_ && isBackground(p)) ++still_bg;
        }

        if (persistence_debug_)
        {
            double fx = 0.0, fy = 0.0;
            for (const auto& q : oldest.pts) { fx += q.x; fy += q.y; }
            fx /= std::max<std::size_t>(1, oldest.pts.size());
            fy /= std::max<std::size_t>(1, oldest.pts.size());
            RCLCPP_INFO(get_logger(), "PERS t=%.2f id=%d pos=%.2f,%.2f ref_age=%.2f ref_shift=%.2f "
                        "pts=%zu visible=%zu still=%zu still_bg=%zu occluded=%zu fp=%.2f,%.2f refc=%.2f,%.2f",
                        stamp.seconds(), t.id, t.position.x, t.position.y, age,
                        distWorld(oldest.center, t.position), oldest.pts.size(), visible, still,
                        still_bg, occluded, fx, fy, oldest.center.x, oldest.center.y);
        }
        if (visible < static_cast<std::size_t>(persistence_min_points_)) return;

        const double value = static_cast<double>(still) /
                             static_cast<double>(visible);
        if (!t.has_persistence)
        {
            t.persistence = value;
            t.has_persistence = true;
        }
        else
        {
            t.persistence += persistence_smoothing_ * (value - t.persistence);
        }
        ++t.persistence_samples;
        t.persistence_age = age;

        // Accumulate a verdict instead of trusting any single cycle: sensor
        // sparsity makes an individual footprint check noisy, but a fence
        // reads "still there" over and over while a mover never does.
        if (value >= static_confirm_persistence_)
        {
            if (++t.static_evidence >= static_confirm_samples_)
                t.confirmed_static = true;
        }
        else if (value <= moving_persistence_)
        {
            t.static_evidence = 0;
            t.confirmed_static = false;
        }
    }

    bool isBackground(const Point2D& p) const
    {
        const auto it = bg_.find(cellKeyFor(cellIndexFor(p.x, bg_cell_), cellIndexFor(p.y, bg_cell_)));
        return it != bg_.end() && it->second.hits >= bg_min_hits_ &&
               it->second.last - it->second.first >= bg_min_time_;
    }

    bool currentCloudOccupied(const Point2D& p) const
    {
        // With background subtraction the grid holds only foreground points, so
        // a wall next to a walking person no longer "occupies" the spot the person
        // left; a footprint point lying on the background itself still counts.
        if (background_subtraction_)
        {
            for (int dx = -bg_occupied_cells_; dx <= bg_occupied_cells_; ++dx)
                for (int dy = -bg_occupied_cells_; dy <= bg_occupied_cells_; ++dy)
                    if (isBackground(Point2D{p.x + dx * bg_cell_, p.y + dy * bg_cell_})) return true;
        }
        const double r2 = occupancy_match_radius_ * occupancy_match_radius_;
        const int32_t cx = cellIndexFor(p.x, occupancy_match_radius_);
        const int32_t cy = cellIndexFor(p.y, occupancy_match_radius_);

        int support = 0;
        for (int dx = -1; dx <= 1; ++dx)
        {
            for (int dy = -1; dy <= 1; ++dy)
            {
                const auto it = current_grid_.find(cellKeyFor(cx + dx, cy + dy));
                if (it == current_grid_.end()) continue;
                for (const auto& q : it->second)
                {
                    const double ddx = p.x - q.x, ddy = p.y - q.y;
                    if (ddx * ddx + ddy * ddy <= r2 &&
                        ++support >= occupancy_support_count_)
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    void pushFootprint(Track& t, const Segment& s, const rclcpp::Time& stamp)
    {
        Footprint f;
        f.stamp = stamp;
        f.center = t.position;
        const std::size_t step =
            std::max<std::size_t>(1, s.points.size() / footprint_points_);
        for (std::size_t i = 0; i < s.points.size(); i += step)
            f.pts.push_back(Point2D{s.points[i].x_world, s.points[i].y_world});

        if (!t.footprints.empty() && stamp < t.footprints.back().stamp)
            t.footprints.clear();
        t.footprints.push_back(std::move(f));

        while (t.footprints.size() > 1 &&
               (stamp - t.footprints.front().stamp).seconds() >
                   std::max(persistence_delay_ + persistence_keep_extra_,
                            persistence_max_lookback_))
        {
            t.footprints.pop_front();
        }
    }

    int azimuthBin(double angle) const
    {
        const int n = static_cast<int>(range_bins_.size());
        int b = static_cast<int>(std::floor((angle + M_PI) / occlusion_bin_));
        return ((b % n) + n) % n;
    }

    void buildRangeImage(const std::vector<ScanPoint>& pts)
    {
        const int n = std::max(1, static_cast<int>(std::ceil(2.0 * M_PI / occlusion_bin_)));
        range_bins_.assign(n, std::numeric_limits<float>::infinity());
        owner_bins_.assign(n, -1);
        for (const auto& p : pts)
        {
            const int b = azimuthBin(p.angle);
            if (p.range < range_bins_[b]) range_bins_[b] = static_cast<float>(p.range);
        }
    }

    void assignRangeOwners(const std::vector<Segment>& segments)
    {
        for (std::size_t j = 0; j < segments.size(); ++j)
        {
            for (const auto& p : segments[j].points)
            {
                const int b = azimuthBin(p.angle);
                if (static_cast<float>(p.range) <= range_bins_[b]) owner_bins_[b] = static_cast<int>(j);
            }
        }
    }

    std::vector<ScanPoint> subtractBackground(const std::vector<ScanPoint>& pts,
                                              const rclcpp::Time& stamp)
    {
        const double now = stamp.seconds();
        std::vector<Point2D> people;
        if (person_classification_)
            for (const auto& t : tracks_)
                if (t.is_person) people.push_back(predictTrackPosition(t, stamp));
        const double excl2 = person_bg_exclusion_ * person_bg_exclusion_;
        std::unordered_set<int64_t> hit;
        hit.reserve(pts.size());
        for (const auto& p : pts)
        {
            bool near_person = false;
            for (const auto& q : people)
            {
                const double dx = p.x_world - q.x, dy = p.y_world - q.y;
                if (dx * dx + dy * dy < excl2) { near_person = true; break; }
            }
            if (near_person) continue;
            hit.insert(cellKeyFor(cellIndexFor(p.x_world, bg_cell_),
                                  cellIndexFor(p.y_world, bg_cell_)));
        }
        for (const auto key : hit)
        {
            auto& c = bg_[key];
            if (c.hits == 0) c.first = now;
            ++c.hits;
            c.last = now;
        }
        for (auto it = bg_.begin(); it != bg_.end();)
        {
            const BgCell& c = it->second;
            if (c.last == now) { ++it; continue; }
            bool forget = now - c.last > bg_forget_ || now < c.last;
            if (!forget)
            {
                const int32_t cx = static_cast<int32_t>(it->first >> 32);
                const int32_t cy = static_cast<int32_t>(it->first & 0xffffffff);
                const Point2D local = world_to_sensor_.apply((cx + 0.5) * bg_cell_, (cy + 0.5) * bg_cell_);
                const double r = std::hypot(local.x, local.y);
                if (r < scan_range_max_use_ && !range_bins_.empty())
                {
                    const int n = static_cast<int>(range_bins_.size());
                    const int b0 = azimuthBin(std::atan2(local.y, local.x));
                    forget = true;
                    for (int k = -occlusion_halfwidth_bins_; k <= occlusion_halfwidth_bins_ && forget; ++k)
                        forget = range_bins_[((b0 + k) % n + n) % n] > r + bg_free_margin_;
                }
            }
            it = forget ? bg_.erase(it) : std::next(it);
        }
        std::vector<ScanPoint> out;
        out.reserve(pts.size());
        for (const auto& p : pts)
            if (!isBackground(Point2D{p.x_world, p.y_world})) out.push_back(p);
        return out;
    }

    // Is a point at (range, angle) of the sensor hidden behind a nearer return
    // that does not belong to segment `self`?
    bool occludedFromSensor(double range, double angle, int self) const
    {
        if (range_bins_.empty()) return false;
        const int n = static_cast<int>(range_bins_.size());
        const int b0 = azimuthBin(angle);
        for (int k = -occlusion_halfwidth_bins_; k <= occlusion_halfwidth_bins_; ++k)
        {
            const int b = ((b0 + k) % n + n) % n;
            if (range_bins_[b] < range - occlusion_margin_ && owner_bins_[b] != self)
                return true;
        }
        return false;
    }

    void buildCurrentGrid(const std::vector<ScanPoint>& pts)
    {
        current_grid_.clear();
        for (const auto& p : pts)
        {
            current_grid_[cellKeyFor(cellIndexFor(p.x_world, occupancy_match_radius_),
                                     cellIndexFor(p.y_world, occupancy_match_radius_))]
                .push_back(Point2D{p.x_world, p.y_world});
        }
    }


    // ---- motion evidence over a time window --------------------------

    void pushMotionSample(Track& t, const Point2D& p, const rclcpp::Time& stamp)
    {
        if (!t.motion_history.empty() && stamp < t.motion_history.back().stamp)
            t.motion_history.clear();   // time jumped backwards (bag looped)

        t.motion_history.push_back(MotionSample{stamp, p});
        while (t.motion_history.size() > 1 &&
               (stamp - t.motion_history.front().stamp).seconds() > motion_window_)
        {
            t.motion_history.pop_front();
        }
    }

    // Judge motion from the whole recent history instead of the alpha-beta
    // velocity. The alpha-beta estimate differentiates essentially one
    // measurement pair, so it amplifies position noise by roughly
    // beta/dt (= 2 per metre at these gains): the ~0.1-0.2 m of frame-to-frame
    // jitter a partially-observed cluster's position naturally has lands its
    // apparent speed right on top of min_dynamic_speed_, which is why static
    // objects kept producing predictions no matter how the threshold moved.
    // Fitting a line through a window of samples averages that noise down by
    // roughly sqrt(N), and the two integral measures below are what really
    // separate the cases: over a couple of seconds a jittering static object
    // accumulates plenty of path length but almost no net displacement, while
    // something genuinely travelling accumulates both about equally.
    MotionEvidence analyzeMotion(const Track& t, const rclcpp::Time& stamp) const
    {
        MotionEvidence e;
        const auto& h = t.motion_history;
        if (h.size() < 3) return e;

        e.span = (h.back().stamp - h.front().stamp).seconds();
        if (e.span < min_motion_window_) return e;

        const double t0 = h.front().stamp.seconds();
        const double n = static_cast<double>(h.size());

        double sum_t = 0.0, sum_x = 0.0, sum_y = 0.0;
        for (const auto& s : h)
        {
            sum_t += s.stamp.seconds() - t0;
            sum_x += s.pos.x;
            sum_y += s.pos.y;
        }
        const double mean_t = sum_t / n, mean_x = sum_x / n, mean_y = sum_y / n;

        double stt = 0.0, stx = 0.0, sty = 0.0;
        for (const auto& s : h)
        {
            const double dt = (s.stamp.seconds() - t0) - mean_t;
            stt += dt * dt;
            stx += dt * (s.pos.x - mean_x);
            sty += dt * (s.pos.y - mean_y);
        }
        if (stt < 1e-9) return e;

        e.vx = stx / stt;
        e.vy = sty / stt;
        e.speed = speedNorm(e.vx, e.vy);

        e.net_disp = std::hypot(h.back().pos.x - h.front().pos.x,
                                h.back().pos.y - h.front().pos.y);
        for (std::size_t i = 1; i < h.size(); ++i)
        {
            e.path_len += std::hypot(h[i].pos.x - h[i - 1].pos.x,
                                     h[i].pos.y - h[i - 1].pos.y);
        }
        e.straightness = (e.path_len > 1e-6) ? (e.net_disp / e.path_len) : 0.0;

        // History that has gone stale (track lost for a while) should not
        // keep certifying motion that may be long over.
        if ((stamp - h.back().stamp).seconds() > motion_staleness_) return e;

        e.valid = true;
        return e;
    }

    // ---- small utilities -------------------------------------------

    double clamp(double v, double lo, double hi) const
    {
        return std::max(lo, std::min(hi, v));
    }

    bool validRange(double r) const
    {
        return std::isfinite(r) && r >= scan_range_min_use_ && r <= scan_range_max_use_;
    }

    bool insideAngleROI(double angle) const
    {
        return !use_angle_roi_ || (angle >= angle_min_roi_ && angle <= angle_max_roi_);
    }

    bool insideRangeROI(double range) const
    {
        return !use_range_roi_ || (range >= range_min_roi_ && range <= range_max_roi_);
    }

    double distLaser(const ScanPoint& a, const ScanPoint& b) const
    {
        return std::hypot(a.x_laser - b.x_laser, a.y_laser - b.y_laser);
    }

    double distWorld(const Point2D& a, const Point2D& b) const
    {
        return std::hypot(a.x - b.x, a.y - b.y);
    }

    // ---- cloud processing -------------------------------------------

    // Ground already removed upstream by ground_segmentation_ros2_node, so
    // every point here is a candidate obstacle. Flatten to 2D (x,y) in the
    // cloud's own frame and derive range/angle around that frame's origin,
    // then sort by angle so buildSegments' sequential jump-distance
    // clustering (written for angularly-ordered LaserScan rays) still holds
    // on an otherwise unordered point cloud.
    // One TF lookup for the whole cloud. The z = 0 plane is all this node
    // works in, so the two relevant rows of the rotation matrix suffice and
    // stay exact -- no small-angle assumption about roll/pitch.
    bool lookupPlanarTransform(const std::string& source_frame,
                               const rclcpp::Time& stamp,
                               PlanarTransform& out,
                               const std::string& target_frame_override = "")
    {
        const std::string& target =
            target_frame_override.empty() ? output_frame_ : target_frame_override;
        geometry_msgs::msg::TransformStamped tf;
        try
        {
            tf = tf_buffer_->lookupTransform(target, source_frame, stamp,
                                             tf2::durationFromSec(0.1));
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                 "Cloud transform failed: %s", ex.what());
            return false;
        }

        const auto& q = tf.transform.rotation;
        out.r00 = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
        out.r01 = 2.0 * (q.x * q.y - q.z * q.w);
        out.r10 = 2.0 * (q.x * q.y + q.z * q.w);
        out.r11 = 1.0 - 2.0 * (q.x * q.x + q.z * q.z);
        out.tx = tf.transform.translation.x;
        out.ty = tf.transform.translation.y;
        out.tz = tf.transform.translation.z;
        return true;
    }

    std::vector<ScanPoint> extractValidPointsFromCloud(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg,
        const PlanarTransform& to_world)
    {
        std::vector<ScanPoint> pts;
        pts.reserve(static_cast<std::size_t>(cloud_msg->width) * cloud_msg->height);

        sensor_msgs::PointCloud2ConstIterator<float> it_x(*cloud_msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> it_y(*cloud_msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> it_z(*cloud_msg, "z");

        int idx = 0;
        for (; it_x != it_x.end(); ++it_x, ++it_y, ++it_z, ++idx)
        {
            const double x = static_cast<double>(*it_x);
            const double y = static_cast<double>(*it_y);
            if (!std::isfinite(x) || !std::isfinite(y)) continue;

            const double range = std::hypot(x, y);
            const double angle = std::atan2(y, x);
            if (!validRange(range) || !insideAngleROI(angle) || !insideRangeROI(range))
                continue;

            ScanPoint p;
            p.range = range;
            p.angle = angle;
            p.x_laser = x;
            p.y_laser = y;
            const Point2D w = to_world.apply(x, y);
            p.x_world = w.x;
            p.y_world = w.y;
            p.index = idx;
            p.z = static_cast<double>(*it_z) + to_world.tz;
            pts.push_back(p);
        }

        std::sort(pts.begin(), pts.end(),
                  [](const ScanPoint& a, const ScanPoint& b) { return a.angle < b.angle; });
        return pts;
    }

    // Span of the cluster along its own principal axis and across it, via a
    // 2x2 covariance eigen-decomposition and an exact projection of every
    // point onto the resulting axes.
    void computeSegmentExtent(const std::vector<ScanPoint>& raw,
                              double& extent, double& thickness) const
    {
        const double n = static_cast<double>(raw.size());
        double mx = 0.0, my = 0.0;
        for (const auto& p : raw) { mx += p.x_laser; my += p.y_laser; }
        mx /= n; my /= n;

        double cxx = 0.0, cxy = 0.0, cyy = 0.0;
        for (const auto& p : raw)
        {
            const double dx = p.x_laser - mx;
            const double dy = p.y_laser - my;
            cxx += dx * dx; cxy += dx * dy; cyy += dy * dy;
        }
        cxx /= n; cxy /= n; cyy /= n;

        // Dominant eigenvector direction of the covariance matrix.
        const double angle = 0.5 * std::atan2(2.0 * cxy, cxx - cyy);
        const double ux = std::cos(angle), uy = std::sin(angle);

        double min_u = std::numeric_limits<double>::infinity();
        double max_u = -std::numeric_limits<double>::infinity();
        double min_v = std::numeric_limits<double>::infinity();
        double max_v = -std::numeric_limits<double>::infinity();
        for (const auto& p : raw)
        {
            const double dx = p.x_laser - mx;
            const double dy = p.y_laser - my;
            const double u =  dx * ux + dy * uy;
            const double v = -dx * uy + dy * ux;
            min_u = std::min(min_u, u); max_u = std::max(max_u, u);
            min_v = std::min(min_v, v); max_v = std::max(max_v, v);
        }

        extent = max_u - min_u;
        thickness = max_v - min_v;
    }

    // A person is a narrow cluster reaching down near the floor and up to about
    // the top of what the sensor can see at that range (its upper beam sets the
    // ceiling: ~1 m at 2 m, ~1.5 m at 4 m), but not taller than a person.
    bool personLike(const Segment& s) const
    {
        if (s.points.size() < static_cast<std::size_t>(person_min_points_)) return false;
        if (s.extent < person_min_extent_ || s.extent > person_max_extent_) return false;
        if (s.thickness > person_max_extent_ || s.thickness < person_min_thickness_) return false;
        if (s.z_min > person_max_bottom_ || s.z_max > person_max_top_) return false;
        const double visible_top = person_sensor_height_ + s.mean_range * std::tan(person_upper_fov_);
        const double needed_top = std::min(person_top_cap_, visible_top - person_top_margin_);
        return s.z_max >= needed_top;
    }

    // Only something that has walked is a person: door frames, wall ends and
    // chair backs are person-shaped too, and a static one labelled a person
    // would be published forever and keep the background from absorbing it.
    void maybeLatchPerson(Track& t) const
    {
        if (!t.is_person && t.has_moved && t.person_hits >= person_confirm_hits_ &&
            t.person_hits >= person_confirm_ratio_ * t.seen_frames)
            t.is_person = true;
    }

    void updatePersonEvidence(Track& t, const Segment& s) const
    {
        ++t.seen_frames;
        if (s.person_like) ++t.person_hits;
        t.recent_like = ((t.recent_like << 1) | (s.person_like ? 1u : 0u)) & 0x3ffu;
        maybeLatchPerson(t);
    }

    void finalizeSegment(const std::vector<ScanPoint>& raw, std::vector<Segment>& out)
    {
        if (raw.size() < static_cast<std::size_t>(segment_min_points_))
        { ++stat_rej_minpts_; return; }
        if (raw.size() > static_cast<std::size_t>(segment_max_points_))
        { ++stat_rej_maxpts_; return; }

        Segment s;
        s.points = raw;

        double sum_r = 0.0, sum_a = 0.0;
        for (const auto& p : raw) { sum_r += p.range; sum_a += p.angle; }
        s.mean_range = sum_r / raw.size();
        s.mean_angle = sum_a / raw.size();
        computeSegmentExtent(raw, s.extent, s.thickness);

        if (s.extent < segment_min_width_) { ++stat_rej_small_; return; }
        if (s.extent > segment_max_width_) { ++stat_rej_big_; return; }
        s.z_min = std::numeric_limits<double>::infinity();
        s.z_max = -std::numeric_limits<double>::infinity();
        for (const auto& p : raw) { s.z_min = std::min(s.z_min, p.z); s.z_max = std::max(s.z_max, p.z); }
        s.person_like = personLike(s);
        out.push_back(s);
    }

    // Euclidean (radius-connected) clustering over the raw 2D point set,
    // using a uniform spatial hash grid (cell size = segment_jump_distance_)
    // for O(N) average neighbor queries and union-find to merge points
    // within segment_jump_distance_ of each other into one cluster. Replaces
    // the old angle-sorted 1D jump-distance walk, which assumed a
    // sequentially-swept LaserScan; on an unordered pointcloud-derived point
    // set that assumption let spatially close points end up in different
    // segments (or vice versa) purely because of where they fell in the
    // angular sort, which was the dominant source of the segment
    // composition/position instability seen once the predictor moved to
    // consuming /ground_segmentation/obstacle_points directly.
    std::vector<Segment> buildSegments(const std::vector<ScanPoint>& pts)
    {
        std::vector<Segment> segments;
        if (pts.empty()) return segments;

        const double cell = std::max(segment_jump_distance_, 1e-3);
        auto cellIndex = [cell](double v) {
            return static_cast<int32_t>(std::floor(v / cell));
        };
        auto cellKey = [](int32_t cx, int32_t cy) -> int64_t {
            return (static_cast<int64_t>(cx) << 32) | static_cast<uint32_t>(cy);
        };

        std::unordered_map<int64_t, std::vector<int>> grid;
        grid.reserve(pts.size());
        for (std::size_t i = 0; i < pts.size(); ++i)
        {
            const int64_t key = cellKey(cellIndex(pts[i].x_laser), cellIndex(pts[i].y_laser));
            grid[key].push_back(static_cast<int>(i));
        }

        DisjointSet ds(static_cast<int>(pts.size()));
        const double jump2 = segment_jump_distance_ * segment_jump_distance_;

        for (std::size_t i = 0; i < pts.size(); ++i)
        {
            const int32_t cx = cellIndex(pts[i].x_laser);
            const int32_t cy = cellIndex(pts[i].y_laser);

            for (int dx = -1; dx <= 1; ++dx)
            {
                for (int dy = -1; dy <= 1; ++dy)
                {
                    const auto it = grid.find(cellKey(cx + dx, cy + dy));
                    if (it == grid.end()) continue;

                    for (int j : it->second)
                    {
                        if (j <= static_cast<int>(i)) continue;
                        const double ddx = pts[i].x_laser - pts[j].x_laser;
                        const double ddy = pts[i].y_laser - pts[j].y_laser;
                        if (ddx * ddx + ddy * ddy <= jump2)
                            ds.unite(static_cast<int>(i), j);
                    }
                }
            }
        }

        std::unordered_map<int, std::vector<ScanPoint>> clusters;
        for (std::size_t i = 0; i < pts.size(); ++i)
            clusters[ds.find(static_cast<int>(i))].push_back(pts[i]);

        stat_clusters_ = clusters.size();
        stat_rej_minpts_ = stat_rej_maxpts_ = stat_rej_small_ = stat_rej_big_ = 0;
        for (auto& entry : clusters)
        {
            std::vector<ScanPoint>& cluster_pts = entry.second;
            // Keep points angle-sorted within each cluster: downstream code
            // (estimateSegmentCenterLaser) uses the front/back points to
            // derive a tangent/normal for near-side/far-side disambiguation.
            std::sort(cluster_pts.begin(), cluster_pts.end(),
                      [](const ScanPoint& a, const ScanPoint& b) { return a.angle < b.angle; });
            finalizeSegment(cluster_pts, segments);
        }

        return segments;
    }

    // ---- segment geometry ------------------------------------------

    // Centroid over every point in the segment, not just the two angular
    // extremes: with the dense pointcloud-derived segments (dozens to
    // hundreds of points) the extreme points are the noisiest ones, and a
    // first/last average made the estimated center jump between frames
    // enough to break track continuity or masquerade as velocity.
    Point2D segmentMidpointLaser(const Segment& s) const
    {
        double sum_x = 0.0, sum_y = 0.0;
        for (const auto& p : s.points)
        {
            sum_x += p.x_laser;
            sum_y += p.y_laser;
        }
        const double n = static_cast<double>(s.points.size());
        return {sum_x / n, sum_y / n};
    }

    Point2D shiftPoint(const Point2D& origin, const Point2D& dir, double distance) const
    {
        return {origin.x + dir.x * distance, origin.y + dir.y * distance};
    }

    // ref == nullptr: no candidate track to disambiguate against, pick the
    // candidate farther from the sensor. ref != nullptr: pick whichever
    // candidate is closer (in world frame) to *ref (a specific track's
    // predicted position).
    bool estimateSegmentCenterLaser(const Segment& s,
                                    const std::string& laser_frame,
                                    const rclcpp::Time& stamp,
                                    Point2D& center_laser,
                                    const Point2D* ref = nullptr)
    {
        const Point2D midpoint = segmentMidpointLaser(s);
        const ScanPoint& first = s.points.front();
        const ScanPoint& last  = s.points.back();

        Point2D tangent;
        tangent.x = last.x_laser - first.x_laser;
        tangent.y = last.y_laser - first.y_laser;

        const double tangent_norm = std::sqrt(tangent.x * tangent.x + tangent.y * tangent.y);
        if (tangent_norm < 1e-6)
        {
            center_laser = midpoint;
            return true;
        }

        tangent.x /= tangent_norm;
        tangent.y /= tangent_norm;

        Point2D normal_a{-tangent.y,  tangent.x};
        Point2D normal_b{ tangent.y, -tangent.x};

        const Point2D candidate_a = shiftPoint(midpoint, normal_a, object_half_extent_);
        const Point2D candidate_b = shiftPoint(midpoint, normal_b, object_half_extent_);

        if (!ref)
        {
            const double range_a = std::hypot(candidate_a.x, candidate_a.y);
            const double range_b = std::hypot(candidate_b.x, candidate_b.y);
            center_laser = (range_a >= range_b) ? candidate_a : candidate_b;
            return true;
        }

        Point2D cand_a_world, cand_b_world;
        if (!laserPointToWorld(candidate_a, laser_frame, stamp, cand_a_world) ||
            !laserPointToWorld(candidate_b, laser_frame, stamp, cand_b_world))
        {
            center_laser = midpoint;
            return true;
        }

        // Two disambiguation signals: geometric (farther from the sensor is
        // almost always the true far side of the object, and is stable
        // frame to frame since it only depends on this segment) and
        // kinematic (closer to the track's predicted position, which is
        // what actually matters when the object is genuinely moving). They
        // usually agree. When they don't, trust kinematics only if it wins
        // by a clear margin -- otherwise a near-tie in predicted-position
        // distance (typical while viewing a static object near a symmetric
        // angle) flips the choice every few frames, and the resulting
        // ~2*object_half_extent_ position jump gets read by the alpha-beta
        // filter as spurious velocity on an object that never moved.
        const double range_a = std::hypot(candidate_a.x, candidate_a.y);
        const double range_b = std::hypot(candidate_b.x, candidate_b.y);
        const bool geometric_prefers_a = range_a >= range_b;

        const double da = distWorld(cand_a_world, *ref);
        const double db = distWorld(cand_b_world, *ref);
        const bool kinematic_prefers_a = da <= db;

        bool prefer_a = geometric_prefers_a;
        if (geometric_prefers_a != kinematic_prefers_a)
        {
            const double kinematic_margin = std::fabs(da - db);
            if (kinematic_margin > center_side_hysteresis_ * object_half_extent_)
                prefer_a = kinematic_prefers_a;
        }

        center_laser = prefer_a ? candidate_a : candidate_b;
        return true;
    }

    // ---- TF helper --------------------------------------------------

    bool laserPointToWorld(const Point2D& p_laser,
                           const std::string& laser_frame,
                           const rclcpp::Time& stamp,
                           Point2D& p_world)
    {
        geometry_msgs::msg::PointStamped in_pt, out_pt;
        in_pt.header.stamp = stamp;
        in_pt.header.frame_id = laser_frame;
        in_pt.point.x = p_laser.x;
        in_pt.point.y = p_laser.y;

        try
        {
            tf_buffer_->transform(in_pt, out_pt, output_frame_, tf2::durationFromSec(0.1));
        }
        catch (const tf2::TransformException& ex)
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "Point transform failed: %s", ex.what());
            return false;
        }

        p_world.x = out_pt.point.x;
        p_world.y = out_pt.point.y;
        return true;
    }

    // ---- segment <-> track assignment --------------------------------

    struct Assignment
    {
        std::vector<int> track_to_segment;   // size == tracks_.size(), -1 if unmatched
        std::vector<Point2D> track_measurement_world;
        std::vector<bool> segment_used;      // size == segments.size()
    };

    Assignment assignSegmentsToTracks(const std::vector<Segment>& segments,
                                      const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg,
                                      const rclcpp::Time& stamp)
    {
        Assignment result;
        result.track_to_segment.assign(tracks_.size(), -1);
        result.track_measurement_world.assign(tracks_.size(), Point2D{0.0, 0.0});
        result.segment_used.assign(segments.size(), false);

        struct Candidate { std::size_t track_i; std::size_t seg_j; double cost; Point2D world; };
        std::vector<Candidate> candidates;

        for (std::size_t i = 0; i < tracks_.size(); ++i)
        {
            const Point2D assoc_ref = predictTrackPosition(tracks_[i], stamp);
            const bool person = person_classification_ && tracks_[i].is_person;
            double gate = max_association_distance_ + object_half_extent_;
            if (person)
                gate += person_gate_growth_ *
                        std::min(std::max(0.0, (stamp - tracks_[i].last_stamp).seconds()),
                                 person_track_timeout_);

            for (std::size_t j = 0; j < segments.size(); ++j)
            {
                const bool continuous =
                    (stamp - tracks_[i].last_stamp).seconds() <= person_assoc_continuity_;
                if (person && !segments[j].person_like &&
                    (!continuous || segments[j].extent > person_assoc_max_extent_)) continue;
                const double seg_gate = (person && !segments[j].person_like)
                    ? person_assoc_nonperson_gate_ : gate;
                std::vector<Point2D> candidates_laser;
                Point2D est_center;
                if (estimateSegmentCenterLaser(segments[j], cloud_msg->header.frame_id,
                                               stamp, est_center, &assoc_ref))
                    candidates_laser.push_back(est_center);
                candidates_laser.push_back(segmentMidpointLaser(segments[j]));

                double best = std::numeric_limits<double>::infinity();
                Point2D best_world{};
                for (const Point2D& cl : candidates_laser)
                {
                    Point2D cw;
                    if (!laserPointToWorld(cl, cloud_msg->header.frame_id, stamp, cw))
                        continue;
                    const double d = distWorld(cw, assoc_ref);
                    if (d > seg_gate)
                        continue;
                    if (d < best)
                    {
                        best = d;
                        best_world = cw;
                    }
                }

                if (std::isfinite(best))
                    candidates.push_back({i, j, best, best_world});
            }
        }

        std::sort(candidates.begin(), candidates.end(),
                  [](const Candidate& a, const Candidate& b) { return a.cost < b.cost; });

        std::vector<bool> track_claimed(tracks_.size(), false);
        for (const auto& c : candidates)
        {
            if (track_claimed[c.track_i] || result.segment_used[c.seg_j])
                continue;
            track_claimed[c.track_i] = true;
            result.segment_used[c.seg_j] = true;
            result.track_to_segment[c.track_i] = static_cast<int>(c.seg_j);
            result.track_measurement_world[c.track_i] = c.world;
        }

        return result;
    }

    // ---- publishing -------------------------------------------------

    void publishDetectedPose(const Point2D& p, const rclcpp::Time& stamp)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header.stamp = stamp;
        pose.header.frame_id = output_frame_;
        pose.pose.orientation.w = 1.0;
        pose.pose.position.x = p.x;
        pose.pose.position.y = p.y;
        pose.pose.position.z = z_height_;
        detected_pose_pub_->publish(pose);
    }

    void addDisc(sensor_msgs::msg::PointCloud& cloud, double cx, double cy, double cz)
    {
        for (double ox = -corridor_radius_; ox <= corridor_radius_; ox += point_spacing_)
            for (double oy = -corridor_radius_; oy <= corridor_radius_; oy += point_spacing_)
                if (ox * ox + oy * oy <= corridor_radius_ * corridor_radius_)
                {
                    geometry_msgs::msg::Point32 p;
                    p.x = cx + ox;
                    p.y = cy + oy;
                    p.z = cz;
                    cloud.points.push_back(p);
                }
    }

    void addDenseSegment(sensor_msgs::msg::PointCloud& cloud,
                         double x0, double y0, double z0,
                         double x1, double y1, double z1)
    {
        const double dx = x1 - x0, dy = y1 - y0, dz = z1 - z0;
        const double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
        const int steps = std::max(1, static_cast<int>(std::ceil(dist / point_spacing_)));

        for (int i = 0; i <= steps; ++i)
        {
            const double r = static_cast<double>(i) / steps;
            addDisc(cloud, x0 + r * dx, y0 + r * dy, z0 + r * dz);
        }
    }

    // Result of evaluating one track's prediction for this cycle. Does not
    // publish anything itself; the caller aggregates these across tracks
    // into MarkerArrays and picks the primary track for the singular topics.
    struct TrackPrediction
    {
        bool dynamic{false};
        Point2D origin{0.0, 0.0};
        double vx{0.0};
        double vy{0.0};
        std::vector<geometry_msgs::msg::PoseStamped> poses;
    };

    bool rawMovingVerdict(const Track& t) const
    {
        // Scenery, once proven, stays scenery.
        if (t.confirmed_static) return false;

        const MotionEvidence& ev = t.evidence;
        if (!ev.valid) return false;
        if (ev.speed < min_dynamic_speed_) return false;
        if (ev.net_disp < dynamic_min_disp_ || ev.straightness < dynamic_min_straightness_) return false;
        if (t.last_points < static_cast<std::size_t>(dynamic_min_points_)) return false;
        if (t.last_range > dynamic_max_range_) return false;

        // The decisive test: has the ground this object covered a moment ago
        // actually cleared? A mover leaves; a structure the robot is merely
        // driving past is still standing there however convincingly its
        // visible slice appeared to slide. A verdict drawn from a short
        // lookback has to be emphatic before it counts.
        if (!t.has_persistence) return false;
        const double threshold = (t.persistence_age >= persistence_delay_)
                                     ? max_persistence_
                                     : moving_persistence_;
        return t.persistence <= threshold;
    }

    TrackPrediction buildTrackPrediction(Track& t, const Point2D& origin,
                                         const rclcpp::Time& stamp, double horizon,
                                         const std_msgs::msg::Header& header)
    {
        TrackPrediction result;
        result.origin = origin;

        const bool raw = rawMovingVerdict(t);
        if (raw)
        {
            ++t.dyn_streak;
            t.nondyn_streak = 0;
            t.last_vx = t.evidence.vx;
            t.last_vy = t.evidence.vy;
        }
        else
        {
            ++t.nondyn_streak;
            t.dyn_streak = 0;
        }
        if (t.confirmed_static)
            t.dyn_confirmed = false;
        else if (t.dyn_streak >= dynamic_confirm_cycles_)
            t.dyn_confirmed = true;
        else if (t.nondyn_streak > dynamic_hold_cycles_)
            t.dyn_confirmed = false;
        if (t.dyn_confirmed && !t.has_moved)
        {
            t.has_moved = true;
            maybeLatchPerson(t);
        }
        const bool person = person_classification_ && t.is_person &&
            (t.dyn_confirmed || __builtin_popcount(t.recent_like) >= person_static_min_like_);
        if (!t.dyn_confirmed && !person) return result;

        result.dynamic = true;
        result.vx = t.dyn_confirmed ? t.last_vx : 0.0;
        result.vy = t.dyn_confirmed ? t.last_vy : 0.0;

        for (double time = 0.0; time <= horizon + 1e-6; time += prediction_dt_)
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header = header;
            pose.pose.orientation.w = 1.0;
            pose.pose.position.x = origin.x + result.vx * time;
            pose.pose.position.y = origin.y + result.vy * time;
            pose.pose.position.z = z_height_;
            result.poses.push_back(pose);
        }
        return result;
    }

    visualization_msgs::msg::Marker lineStripMarkerFor(const TrackPrediction& pred,
                                                       const std_msgs::msg::Header& header,
                                                       int id)
    {
        visualization_msgs::msg::Marker marker;
        marker.header = header;
        marker.ns = "predicted_obstacle";
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.05;
        marker.color.r = 1.0;
        marker.color.a = 1.0;
        for (const auto& pose : pred.poses)
            marker.points.push_back(pose.pose.position);
        return marker;
    }

    visualization_msgs::msg::Marker velocityMarkerFor(const TrackPrediction& pred,
                                                       const rclcpp::Time& stamp,
                                                       int id)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = stamp;
        marker.header.frame_id = output_frame_;
        marker.ns = "predicted_obstacle_velocity";
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::ARROW;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.05;
        marker.scale.y = 0.10;
        marker.scale.z = 0.10;
        marker.color.b = 1.0;
        marker.color.g = 0.4;
        marker.color.a = 1.0;

        geometry_msgs::msg::Point p0, p1;
        p0.x = pred.origin.x; p0.y = pred.origin.y; p0.z = z_height_;
        p1.x = pred.origin.x + 0.5 * pred.vx;
        p1.y = pred.origin.y + 0.5 * pred.vy;
        p1.z = z_height_;
        marker.points.push_back(p0);
        marker.points.push_back(p1);
        return marker;
    }

    visualization_msgs::msg::Marker debugSegmentMarkerFor(const Segment& seg,
                                                           const rclcpp::Time& stamp,
                                                           int id,
                                                           const Track& t)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.stamp = stamp;
        marker.header.frame_id = output_frame_;
        marker.ns = "predicted_obstacle_debug_segment";
        marker.id = id;
        marker.type = visualization_msgs::msg::Marker::POINTS;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x = 0.06;
        marker.scale.y = 0.06;
        // Channels carry the statistics the classifier uses, so they are
        // visible in RViz and readable by offline tooling without a bespoke
        // message: red = footprint persistence (1 = never moved), green =
        // straightness, blue = net displacement scaled over 2 m.
        auto unit = [](double v) {
            return static_cast<float>(std::max(0.0, std::min(1.0, v)));
        };
        marker.color.r = unit(t.persistence);
        marker.color.g = unit(t.evidence.straightness);
        marker.color.b = unit(t.evidence.net_disp / 2.0);
        marker.color.a = t.is_person ? 0.9f : 1.0f;   // 0.9 = classified as a person

        for (const auto& sp : seg.points)
        {
            geometry_msgs::msg::Point p;
            p.x = sp.x_world; p.y = sp.y_world; p.z = z_height_;
            marker.points.push_back(p);
        }
        return marker;
    }

    visualization_msgs::msg::Marker deleteMarker(const std::string& ns, int id,
                                                 const rclcpp::Time& stamp) const
    {
        visualization_msgs::msg::Marker m;
        m.header.stamp = stamp;
        m.header.frame_id = output_frame_;
        m.ns = ns;
        m.id = id;
        m.action = visualization_msgs::msg::Marker::DELETE;
        return m;
    }

    // Every valid cluster straight out of buildSegments, before any track
    // association or dynamic/static classification. Lets you see
    // immediately whether an object is being segmented at all (and how
    // many points / what shape) from the very first frame it enters view,
    // independent of whether a track ever spawns for it or how long it
    // takes to be classified as moving -- unlike
    // /predicted_obstacle_debug_segment, which only ever shows segments
    // that already got matched to a track.
    void publishRawSegments(const std::vector<Segment>& segments,
                            const rclcpp::Time& stamp)
    {
        visualization_msgs::msg::MarkerArray array;
        for (std::size_t j = 0; j < segments.size(); ++j)
        {
            visualization_msgs::msg::Marker marker;
            marker.header.stamp = stamp;
            marker.header.frame_id = output_frame_;
            marker.ns = "raw_segment";
            marker.id = static_cast<int>(j);
            marker.type = visualization_msgs::msg::Marker::POINTS;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.pose.orientation.w = 1.0;
            marker.scale.x = 0.04;
            marker.scale.y = 0.04;
            marker.color.r = 1.0;
            marker.color.g = 1.0;
            marker.color.a = 0.8;

            for (const auto& sp : segments[j].points)
            {
                geometry_msgs::msg::Point p;
                p.x = sp.x_world; p.y = sp.y_world; p.z = z_height_;
                marker.points.push_back(p);
            }
            array.markers.push_back(marker);
        }

        for (std::size_t j = segments.size(); j < last_raw_segment_count_; ++j)
            array.markers.push_back(deleteMarker("raw_segment", static_cast<int>(j), stamp));

        last_raw_segment_count_ = segments.size();
        raw_segments_pub_->publish(array);
    }

    void clearPrimaryOutputs(const rclcpp::Time& stamp)
    {
        nav_msgs::msg::Path empty_path;
        empty_path.header.stamp = stamp;
        empty_path.header.frame_id = output_frame_;
        predicted_path_pub_->publish(empty_path);

        sensor_msgs::msg::PointCloud empty_cloud;
        empty_cloud.header = empty_path.header;
        predicted_cloud_pub_->publish(empty_cloud);
    }

    // ---- per-track missing-detection / expiry ------------------------

    enum class MissingOutcome { DEAD_RECKONED, EXPIRED };

    MissingOutcome handleTrackMissing(Track& t, const rclcpp::Time& stamp, Point2D& out_origin)
    {
        const double dt = (stamp - t.last_stamp).seconds();
        double allowed = std::max(track_timeout_, lost_track_prediction_time_);
        if (person_classification_ && t.is_person) allowed = std::max(allowed, person_track_timeout_);

        if (dt < 0.0 || dt > allowed)
            return MissingOutcome::EXPIRED;

        out_origin.x = t.position.x + t.vx * dt;
        out_origin.y = t.position.y + t.vy * dt;

        const double horizon = std::max(prediction_dt_, prediction_time_);
        if (horizon <= 1e-4)
            return MissingOutcome::EXPIRED;

        return MissingOutcome::DEAD_RECKONED;
    }

    // ---- new-track spawning -------------------------------------------

    void spawnNewTracks(const std::vector<Segment>& segments,
                        const Assignment& assignment,
                        const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg,
                        const rclcpp::Time& stamp,
                        visualization_msgs::msg::MarkerArray& debug_array)
    {
        std::vector<std::size_t> unmatched;
        for (std::size_t j = 0; j < segments.size(); ++j)
            if (!assignment.segment_used[j])
                unmatched.push_back(j);

        const int capacity = max_tracks_ - static_cast<int>(tracks_.size());
        if (capacity <= 0 || unmatched.empty()) return;

        if (static_cast<int>(unmatched.size()) > capacity)
        {
            std::sort(unmatched.begin(), unmatched.end(),
                      [&](std::size_t a, std::size_t b) {
                          const double da = segments[a].mean_angle - initial_expected_angle_;
                          const double dr = segments[a].mean_range - initial_expected_range_;
                          const double db = segments[b].mean_angle - initial_expected_angle_;
                          const double dr2 = segments[b].mean_range - initial_expected_range_;
                          return (da * da + dr * dr) < (db * db + dr2 * dr2);
                      });
            unmatched.resize(static_cast<std::size_t>(capacity));
        }

        for (std::size_t j : unmatched)
        {
            Point2D center_laser;
            estimateSegmentCenterLaser(segments[j], cloud_msg->header.frame_id, stamp, center_laser, nullptr);
            Point2D center_world;
            if (!laserPointToWorld(center_laser, cloud_msg->header.frame_id, stamp, center_world))
                continue;

            Track& t = spawnTrack(center_world, stamp);
            t.last_measurement = center_world;
            t.last_range = segments[j].mean_range;
            t.last_extent = segments[j].extent;
            t.last_points = segments[j].points.size();
            updatePersonEvidence(t, segments[j]);
            t.matched_this_cycle = true;
            pushMotionSample(t, center_world, stamp);
            pushFootprint(t, segments[j], stamp);
            debug_array.markers.push_back(debugSegmentMarkerFor(
                segments[j], stamp, t.id, t));
        }
    }

    // ---- main callback ---------------------------------------------

    void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr cloud_msg)
    {
        const rclcpp::Time stamp(cloud_msg->header.stamp);

        PlanarTransform to_world;
        if (!lookupPlanarTransform(cloud_msg->header.frame_id, stamp, to_world))
            return;

        const auto valid_pts = extractValidPointsFromCloud(cloud_msg, to_world);
        if (valid_pts.empty())
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                "No valid obstacle cloud points after ROI filtering");
            handleAllTracksMissing(stamp);
            return;
        }

        // Looked up rather than inverted: the 2x2 block of a 3D rotation is
        // only orthogonal when roll and pitch are zero.
        if (!lookupPlanarTransform(output_frame_, stamp, world_to_sensor_,
                                   cloud_msg->header.frame_id))
            return;

        buildRangeImage(valid_pts);
        const auto fg_pts = background_subtraction_ ? subtractBackground(valid_pts, stamp) : valid_pts;
        buildCurrentGrid(fg_pts);
        const auto segments = buildSegments(fg_pts);
        assignRangeOwners(segments);

        publishRawSegments(segments, stamp);


        if (segments.empty())
        {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "No valid obstacle segments");
            handleAllTracksMissing(stamp);
            return;
        }

        const Assignment assignment = assignSegmentsToTracks(segments, cloud_msg, stamp);

        std_msgs::msg::Header header;
        header.stamp = stamp;
        header.frame_id = output_frame_;

        visualization_msgs::msg::MarkerArray debug_array;
        for (auto& t : tracks_)
        {
            t.matched_this_cycle = false;
            t.pending_dead_reckon = false;
        }

        // 1) Matched tracks: update or (if stale) re-init in place.
        for (std::size_t i = 0; i < tracks_.size(); ++i)
        {
            const int seg_idx = assignment.track_to_segment[i];
            if (seg_idx < 0) continue;

            Track& t = tracks_[i];
            t.matched_this_cycle = true;
            t.last_range = segments[static_cast<std::size_t>(seg_idx)].mean_range;
            t.last_extent = segments[static_cast<std::size_t>(seg_idx)].extent;
            t.last_points = segments[static_cast<std::size_t>(seg_idx)].points.size();
            updatePersonEvidence(t, segments[static_cast<std::size_t>(seg_idx)]);
            if (persistence_debug_)
            {
                const Segment& sg = segments[static_cast<std::size_t>(seg_idx)];
                RCLCPP_INFO(get_logger(), "SEG t=%.2f id=%d pos=%.2f,%.2f n=%zu ext=%.2f thick=%.2f "
                            "zmin=%.2f zmax=%.2f range=%.2f like=%d person=%d moved=%d",
                            stamp.seconds(), t.id, t.position.x, t.position.y, sg.points.size(),
                            sg.extent, sg.thickness, sg.z_min, sg.z_max, sg.mean_range,
                            sg.person_like ? 1 : 0, t.is_person ? 1 : 0, t.has_moved ? 1 : 0);
            }
            const Point2D measurement_world = assignment.track_measurement_world[i];
            t.last_measurement = measurement_world;

            debug_array.markers.push_back(debugSegmentMarkerFor(
                segments[static_cast<std::size_t>(seg_idx)], stamp, t.id, t));

            const double dt = (stamp - t.last_stamp).seconds();
            if (dt < 0.0 || dt > track_timeout_)
            {
                reinitTrackInPlace(t, measurement_world, stamp);
            }
            else if (dt < 1e-4)
            {
                // duplicate timestamp: skip the filter update this cycle
            }
            else
            {
                updateTrack(t, measurement_world, dt);
                t.last_stamp = stamp;
            }

            // History is fed the raw association, not the alpha-beta output,
            // so the window statistics stay independent of that filter's own
            // smoothing and lag.
            pushMotionSample(t, measurement_world, stamp);

            pushFootprint(t, segments[static_cast<std::size_t>(seg_idx)], stamp);
            updatePersistence(t, seg_idx, stamp);

            t.evidence = analyzeMotion(t, stamp);
        }

        // 2) Unmatched existing tracks: dead-reckon or expire. Dead-reckon
        //    state is stored on the Track itself (not a parallel array) so
        //    it survives the erase()/spawn() index churn below.
        std::vector<int> expired_ids;
        for (std::size_t i = 0; i < tracks_.size(); ++i)
        {
            if (assignment.track_to_segment[i] >= 0) continue;

            Point2D origin;
            const MissingOutcome outcome = handleTrackMissing(tracks_[i], stamp, origin);
            if (outcome == MissingOutcome::EXPIRED)
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                    "Track %d expired", tracks_[i].id);
                expired_ids.push_back(tracks_[i].id);
            }
            else
            {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                    "Track %d missing, using predicted continuation", tracks_[i].id);
                tracks_[i].dead_reckon_origin = origin;
                tracks_[i].pending_dead_reckon = true;
            }
        }

        // Erase expired tracks (reverse order to keep indices valid).
        for (int id : expired_ids)
        {
            tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                                         [id](const Track& t) { return t.id == id; }),
                          tracks_.end());
        }

        // 3) Spawn new tracks from unmatched segments (respecting max_tracks_).
        spawnNewTracks(segments, assignment, cloud_msg, stamp, debug_array);

        // 4) Build predictions for every remaining track, aggregate into
        //    MarkerArrays, pick the primary (closest last-matched-range)
        //    track for the backward-compatible singular topics.
        visualization_msgs::msg::MarkerArray marker_array;
        visualization_msgs::msg::MarkerArray velocity_array;
        double best_range = std::numeric_limits<double>::infinity();
        bool have_primary = false;
        TrackPrediction primary_pred;
        Point2D primary_measurement{0.0, 0.0};
        bool primary_matched_this_cycle = false;

        for (std::size_t i = 0; i < tracks_.size(); ++i)
        {
            Track& t = tracks_[i];
            const Point2D origin = t.pending_dead_reckon ? t.dead_reckon_origin : t.position;
            const double horizon = t.pending_dead_reckon
                ? std::max(prediction_dt_, prediction_time_)
                : prediction_time_;

            TrackPrediction pred = buildTrackPrediction(t, origin, stamp, horizon, header);

            if (pred.dynamic)
            {
                marker_array.markers.push_back(lineStripMarkerFor(pred, header, t.id));
                velocity_array.markers.push_back(velocityMarkerFor(pred, stamp, t.id));
                if (publish_agent_tf_ && (stamp - t.last_stamp).seconds() <= agent_tf_max_unmatched_)
                {
                    geometry_msgs::msg::TransformStamped tf;
                    tf.header = header;
                    tf.child_frame_id = agent_tf_prefix_ + std::to_string(t.id);
                    // the latest measurement, not the alpha-beta position: that lags a
                    // walker by 0.4-0.9 m, and a follower losing it at a door then
                    // pursues from behind the corner it cannot see round
                    const Point2D at = (agent_tf_use_measurement_ && t.matched_this_cycle)
                        ? t.last_measurement : pred.origin;
                    tf.transform.translation.x = at.x;
                    tf.transform.translation.y = at.y;
                    const double yaw = std::atan2(pred.vy, pred.vx);
                    tf.transform.rotation.z = std::sin(yaw / 2.0);
                    tf.transform.rotation.w = std::cos(yaw / 2.0);
                    tf_broadcaster_->sendTransform(tf);
                }
            }
            else
            {
                marker_array.markers.push_back(deleteMarker("predicted_obstacle", t.id, stamp));
                velocity_array.markers.push_back(deleteMarker("predicted_obstacle_velocity", t.id, stamp));
            }

            if (pred.dynamic && t.last_range < best_range)
            {
                best_range = t.last_range;
                have_primary = true;
                primary_pred = pred;
                primary_measurement = assignment.track_to_segment[i] >= 0
                    ? assignment.track_measurement_world[i] : origin;
                primary_matched_this_cycle = t.matched_this_cycle;
            }
        }

        for (int id : expired_ids)
        {
            marker_array.markers.push_back(deleteMarker("predicted_obstacle", id, stamp));
            velocity_array.markers.push_back(deleteMarker("predicted_obstacle_velocity", id, stamp));
            debug_array.markers.push_back(deleteMarker("predicted_obstacle_debug_segment", id, stamp));
        }

        if (publish_debug_segment_)
            debug_segment_pub_->publish(debug_array);
        predicted_marker_pub_->publish(marker_array);
        velocity_marker_pub_->publish(velocity_array);

        if (have_primary)
        {
            nav_msgs::msg::Path path;
            path.header = header;
            path.poses = primary_pred.poses;
            predicted_path_pub_->publish(path);

            sensor_msgs::msg::PointCloud cloud;
            cloud.header = header;
            double last_x = primary_pred.origin.x, last_y = primary_pred.origin.y, last_z = z_height_;
            for (const auto& pose : primary_pred.poses)
            {
                addDenseSegment(cloud, last_x, last_y, last_z,
                               pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
                last_x = pose.pose.position.x;
                last_y = pose.pose.position.y;
                last_z = pose.pose.position.z;
            }
            predicted_cloud_pub_->publish(cloud);

            if (primary_matched_this_cycle)
                publishDetectedPose(primary_measurement, stamp);
        }
        else
        {
            clearPrimaryOutputs(stamp);
        }
    }

    void handleAllTracksMissing(const rclcpp::Time& stamp)
    {
        std::vector<int> expired_ids;
        for (auto& t : tracks_)
        {
            Point2D origin;
            if (handleTrackMissing(t, stamp, origin) == MissingOutcome::EXPIRED)
                expired_ids.push_back(t.id);
        }
        for (int id : expired_ids)
        {
            tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                                         [id](const Track& t) { return t.id == id; }),
                          tracks_.end());
        }

        // Always clear markers for every id that expired this cycle, on all
        // three MarkerArray topics with their correct namespaces, regardless
        // of whether any other track survives.
        visualization_msgs::msg::MarkerArray expired_markers;
        visualization_msgs::msg::MarkerArray expired_velocity;
        visualization_msgs::msg::MarkerArray expired_debug;
        for (int id : expired_ids)
        {
            expired_markers.markers.push_back(deleteMarker("predicted_obstacle", id, stamp));
            expired_velocity.markers.push_back(deleteMarker("predicted_obstacle_velocity", id, stamp));
            expired_debug.markers.push_back(deleteMarker("predicted_obstacle_debug_segment", id, stamp));
        }

        if (tracks_.empty())
        {
            clearPrimaryOutputs(stamp);
            predicted_marker_pub_->publish(expired_markers);
            velocity_marker_pub_->publish(expired_velocity);
            if (publish_debug_segment_)
                debug_segment_pub_->publish(expired_debug);
            return;
        }

        // Tracks remain (within timeout) but no scan data at all this cycle:
        // dead-reckon every remaining track the same way scanCallback would.
        std_msgs::msg::Header header;
        header.stamp = stamp;
        header.frame_id = output_frame_;

        visualization_msgs::msg::MarkerArray marker_array = expired_markers;
        visualization_msgs::msg::MarkerArray velocity_array = expired_velocity;
        double best_range = std::numeric_limits<double>::infinity();
        bool have_primary = false;
        TrackPrediction primary_pred;

        for (auto& t : tracks_)
        {
            Point2D origin;
            handleTrackMissing(t, stamp, origin);
            const double horizon = std::max(prediction_dt_, prediction_time_);
            TrackPrediction pred = buildTrackPrediction(t, origin, stamp, horizon, header);

            if (pred.dynamic)
            {
                marker_array.markers.push_back(lineStripMarkerFor(pred, header, t.id));
                velocity_array.markers.push_back(velocityMarkerFor(pred, stamp, t.id));
                if (t.last_range < best_range)
                {
                    best_range = t.last_range;
                    have_primary = true;
                    primary_pred = pred;
                }
            }
            else
            {
                marker_array.markers.push_back(deleteMarker("predicted_obstacle", t.id, stamp));
                velocity_array.markers.push_back(deleteMarker("predicted_obstacle_velocity", t.id, stamp));
            }
        }

        predicted_marker_pub_->publish(marker_array);
        velocity_marker_pub_->publish(velocity_array);
        if (publish_debug_segment_)
            debug_segment_pub_->publish(expired_debug);

        if (have_primary)
        {
            nav_msgs::msg::Path path;
            path.header = header;
            path.poses = primary_pred.poses;
            predicted_path_pub_->publish(path);

            sensor_msgs::msg::PointCloud cloud;
            cloud.header = header;
            double last_x = primary_pred.origin.x, last_y = primary_pred.origin.y, last_z = z_height_;
            for (const auto& pose : primary_pred.poses)
            {
                addDenseSegment(cloud, last_x, last_y, last_z,
                               pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
                last_x = pose.pose.position.x;
                last_y = pose.pose.position.y;
                last_z = pose.pose.position.z;
            }
            predicted_cloud_pub_->publish(cloud);
        }
        else
        {
            clearPrimaryOutputs(stamp);
        }
    }

    // ---- members ----------------------------------------------------

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_cloud_sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr detected_pose_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr predicted_path_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr predicted_cloud_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr predicted_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_segment_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr velocity_marker_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr raw_segments_pub_;

    std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    bool publish_agent_tf_{true};
    std::string agent_tf_prefix_;

    std::string obstacle_cloud_topic_;
    std::string output_frame_;

    double prediction_time_;
    double prediction_dt_;
    double alpha_gain_;
    double beta_gain_;
    double max_speed_;
    double track_timeout_;
    double lost_track_prediction_time_;
    double min_dynamic_speed_;

    double motion_window_;
    double min_motion_window_;
    double motion_staleness_;

    double occupancy_match_radius_;
    int occupancy_support_count_;
    double persistence_delay_;
    double persistence_fast_delay_;
    double persistence_keep_extra_;
    double persistence_min_shift_;
    double persistence_max_lookback_;
    int persistence_min_points_;
    double persistence_smoothing_;
    int footprint_points_;
    double max_persistence_;
    double static_confirm_persistence_;
    int static_confirm_samples_;
    double moving_persistence_;
    PlanarTransform world_to_sensor_;
    std::unordered_map<int64_t, std::vector<Point2D>> current_grid_;
    bool persistence_occlusion_aware_;
    struct BgCell { double first{0.0}; double last{0.0}; int hits{0}; };
    std::unordered_map<int64_t, BgCell> bg_;
    bool background_subtraction_;
    double bg_cell_;
    double bg_min_time_;
    int bg_min_hits_;
    double bg_forget_;
    double bg_free_margin_;
    int bg_occupied_cells_;
    int dynamic_confirm_cycles_;
    int dynamic_hold_cycles_;
    double agent_tf_max_unmatched_;
    bool agent_tf_use_measurement_;
    bool person_classification_;
    double person_min_extent_;
    double person_max_extent_;
    double person_min_thickness_;
    double person_max_bottom_;
    double person_top_cap_;
    double person_top_margin_;
    double person_max_top_;
    double person_sensor_height_;
    double person_upper_fov_;
    int person_min_points_;
    int person_confirm_hits_;
    double person_confirm_ratio_;
    double person_track_timeout_;
    double person_gate_growth_;
    double person_bg_exclusion_;
    double person_assoc_max_extent_;
    double person_assoc_continuity_;
    double person_assoc_nonperson_gate_;
    int person_static_min_like_;
    double dynamic_min_disp_;
    double dynamic_min_straightness_;
    int dynamic_min_points_;
    double dynamic_max_range_;
    bool persistence_debug_;
    double occlusion_margin_;
    double occlusion_bin_;
    int occlusion_halfwidth_bins_;
    // Nearest return per azimuth bin of the current scan (sensor frame) and the
    // segment it belongs to (-1: no segment).
    std::vector<float> range_bins_;
    std::vector<int> owner_bins_;

    std::size_t stat_clusters_{0}, stat_rej_minpts_{0}, stat_rej_maxpts_{0};
    std::size_t stat_rej_small_{0}, stat_rej_big_{0};

    double point_spacing_;
    double corridor_radius_;
    double object_half_extent_;
    double center_side_hysteresis_;
    double z_height_;

    double scan_range_min_use_;
    double scan_range_max_use_;
    double segment_jump_distance_;
    int segment_min_points_;
    int segment_max_points_;
    double segment_min_width_;
    double segment_max_width_;

    bool use_angle_roi_;
    double angle_min_roi_;
    double angle_max_roi_;
    bool use_range_roi_;
    double range_min_roi_;
    double range_max_roi_;

    double initial_expected_angle_;
    double initial_expected_range_;
    double max_association_distance_;
    bool publish_debug_segment_;
    int max_tracks_;

    std::vector<Track> tracks_;
    int next_track_id_{0};
    std::size_t last_raw_segment_count_{0};
};

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<DynamicObstaclePredictor>());
    rclcpp::shutdown();
    return 0;
}
