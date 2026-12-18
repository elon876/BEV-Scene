#ifndef BEV_SCENE_LOOP_DETECTION_H
#define BEV_SCENE_LOOP_DETECTION_H

#include <cfloat>
#include <map>
#include <memory>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/features2d.hpp>

#include "bev_scene/types.h"

namespace bev_scene {
namespace loop {

struct RingSector {
    float height_sum = 0;
    float height_sum_sq = 0;
    float intensity_sum = 0;
    float max_height = -FLT_MAX;
    int point_count = 0;

    float r_sum = 0, g_sum = 0, b_sum = 0;
    int color_point_count = 0;

    inline void addPoint(float height, float intensity) {
        height_sum += height;
        height_sum_sq += height * height;
        intensity_sum += intensity;
        max_height = std::max(max_height, height);
        point_count++;
    }

    inline void addColorPoint(uint8_t r, uint8_t g, uint8_t b) {
        r_sum += r;
        g_sum += g;
        b_sum += b;
        color_point_count++;
    }

    inline float getMeanHeight() const {
        return point_count > 0 ? height_sum / point_count : 0.0f;
    }

    inline float getHeightVariance() const {
        if (point_count <= 0) {
            return 0.0f;
        }
        const float mean = getMeanHeight();
        return std::max(0.0f, height_sum_sq / point_count - mean * mean);
    }

    inline float getMeanIntensity() const {
        return point_count > 0 ? intensity_sum / point_count : 0.0f;
    }

    inline float getMeanR() const {
        return color_point_count > 0 ? r_sum / color_point_count : 0.0f;
    }

    inline float getMeanG() const {
        return color_point_count > 0 ? g_sum / color_point_count : 0.0f;
    }

    inline float getMeanB() const {
        return color_point_count > 0 ? b_sum / color_point_count : 0.0f;
    }

    inline void reset() {
        height_sum = 0;
        height_sum_sq = 0;
        intensity_sum = 0;
        max_height = -FLT_MAX;
        point_count = 0;

        r_sum = g_sum = b_sum = 0;
        color_point_count = 0;
    }

    inline void resetGeometricData() {
        height_sum = 0;
        height_sum_sq = 0;
        intensity_sum = 0;
        max_height = -FLT_MAX;
        point_count = 0;
    }

};

struct RingSignature {
    float mean_height = 0;
    float height_variance = 0;
    float mean_intensity = 0;
    float point_density = 0;
    float sector_variance = 0;

    float mean_r = 0, mean_g = 0, mean_b = 0;

    int dominant_feature_idx = -1;
    float feature_strength = 0;
};

struct GridFeature {
    int keypoint_idx;
    int camera_idx;
    int descriptor_row;
};

struct CameraFeatures {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    std::vector<cv::KeyPoint> keypoints;
    cv::Mat descriptors;
    SE3 camera_pose;
};

struct StructuralPattern {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Eigen::Vector2d center;
    double orientation;
    std::vector<double> signature;
};

class BevDescriptor {
public:
    BevDescriptor(const LoopClosureConfig& config);

    void generateFromLidar(
            const PointCloudXYZI::Ptr& lidar_scan);

    std::vector<RingSignature> ring_signatures;
    void processColoredPointCloud(const PointCloudXYZRGB::Ptr& colored_cloud);

    cv::Mat getPolarGridImage() const;

    struct PolarAlign { double peak = 0.0; double sharp = 0.0; };
    PolarAlign polarAlignment(const BevDescriptor& other, bool use_color) const;

    struct PolarAlignCurves {
        int n_theta = 60;
        int valid_rings_str = 0;
        int valid_rings_col = 0;
        int colored_sectors_q = 0;
        int colored_sectors_c = 0;
        int occupied_sectors_q = 0;
        int occupied_sectors_c = 0;
        std::vector<double> profile_str;
        std::vector<double> profile_col_gray;
        std::vector<double> profile_rgb3_cos;
        std::vector<double> profile_rgb3_mask;
        std::vector<double> profile_rgb3_mraw;
        std::vector<double> profile_rgb3_opp;
        std::vector<double> profile_g0, profile_g1, profile_g2, profile_g3, profile_g4, profile_g6;
        std::vector<double> profile_pert_scale;
        std::vector<double> profile_pert_add;
        std::vector<double> profile_pert_wb;
        std::vector<double> profile_rgb_sim;
        std::vector<double> profile_chroma;
        std::vector<double> profile_rgb_iou;
        std::vector<double> profile_int;
    };
    PolarAlignCurves polarAlignmentCurves(const BevDescriptor& other, int n_theta = 60) const;

    struct CompactEvidence {
        double e_pos = 0.0;
        double e_neg = 0.0;
        double a_col_kstar = 0.0;
        double conflict = 0.0;
        int valid_rings_col = 0;
        int k_star = 0;
        double headroom = 0.0;
    };
    CompactEvidence computeCompactEvidence(const BevDescriptor& other, double gamma_c, int n_theta = 60) const;

    double computeBEVGeometricEntropy() const;

    double computeBEVGeometricObservability() const;

private:
    int num_rings = 16;
    std::vector<int> sectors_per_ring;
    std::vector<float> ring_radii;
    std::vector<std::vector<RingSector>> polar_grid;
    char projection_axis_;

    Eigen::Vector2d polarToPoint(int ring_idx, int sector_idx, double angle_offset = 0.0) const;

    void initializePolarGrid(double max_radius);
    void extractPolarFeatures();
    void computeRingSignatures();
    void initializeBevMaps(double resolution, int size);

    cv::Mat bev_height_map_;
    cv::Mat bev_intensity_map_;
    cv::Mat bev_density_map_;
    cv::Mat bev_visual_feature_map_;
    cv::Mat bev_color_map_;
    LoopClosureConfig config_;

    double resolution_;
    int grid_size_;
    double grid_center_x_;
    double grid_center_y_;

    cv::Mat descriptors_;
    std::vector<cv::KeyPoint> keypoints_;

    std::vector<StructuralPattern> structural_patterns_;

    std::vector<CameraFeatures> camera_features_;

    std::map<int, std::map<int, std::vector<GridFeature>>> grid_features_;

    Eigen::Vector2d pose_centroid_;

    bool pointToGrid(double x, double y, double z, int &grid_x, int &grid_y) const;

    bool pointToPolar(double x, double y, double z, int &ring_idx, int &sector_idx) const;
};

struct LoopCandidate {
    int keyframe_id = -1;
    std::shared_ptr<BevDescriptor> descriptor;
};

class LoopDetector {
public:
    explicit LoopDetector(const LoopClosureConfig& config) : config_(config) {}

    double computeLidarSimilarity(
            const std::shared_ptr<BevDescriptor>& current_descriptor,
            const std::shared_ptr<BevDescriptor>& candidate_descriptor) const;

    struct SimilarityDistribution {
        std::vector<double> lidar_scores;
        std::vector<double> visual_scores;
        std::vector<int> candidate_ids;
        std::vector<double> peak_color;
        std::vector<double> peak_intensity;
        std::vector<double> sharp_color;
        std::vector<double> sharp_intensity;
        std::vector<double> compact_e_pos;
        std::vector<double> compact_e_neg;
        std::vector<double> compact_headroom;
    };

    SimilarityDistribution computeTopNSimilarities(
            const std::shared_ptr<BevDescriptor>& current_descriptor,
            const std::vector<LoopCandidate>& candidates,
            int top_n) const;

    double computeSeparability(const std::vector<double>& similarity_scores) const;

    double fusePairBase(double s_lidar, double s_visual, bool use_visual) const;

    double fuseGated(double s_lidar, double sharp_color, double sharp_intensity) const;

    struct FusionResult {
        double fused_score;
        double lidar_weight;
        double visual_weight;
        double lidar_uncertainty;
        double visual_uncertainty;
        int best_candidate_id;
    };

    FusionResult uncertaintyAwareFusion(
            const SimilarityDistribution& sim_dist,
            double D_geom) const;

private:
    LoopClosureConfig config_;

    double matchPolarFeatures(const std::vector<RingSignature>& signatures1,
                              const std::vector<RingSignature>& signatures2) const;
};

}
}

#endif
