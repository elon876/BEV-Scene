#include "bev_scene/loop_detection.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

#include <opencv2/imgproc.hpp>

#include "bev_scene/log.h"

namespace bev_scene {
namespace loop {

void BevDescriptor::initializePolarGrid(double max_radius) {
    ring_radii.resize(num_rings);
    sectors_per_ring.resize(num_rings);

    double base = pow(max_radius, 1.0 / num_rings);

    for (int i = 0; i < num_rings; i++) {
        ring_radii[i] = pow(base, i + 1);

        sectors_per_ring[i] = std::max(8, 8 + i * 4);
    }

    polar_grid.resize(num_rings);
    for (int i = 0; i < num_rings; i++) {
        polar_grid[i].resize(sectors_per_ring[i]);
    }

    ring_signatures.resize(num_rings);

    BEV_LOG_INFO("Initialized polar grid with %d rings, max radius %.2f m", num_rings, max_radius);
}

BevDescriptor::BevDescriptor(const LoopClosureConfig& config) : config_(config) {
    resolution_ = config.bev_resolution;
    grid_size_ = config.bev_size;
    grid_center_x_ = 0.0;
    grid_center_y_ = 0.0;
    projection_axis_ = config.projection_axis;
    initializeBevMaps(resolution_, grid_size_);

    double max_radius = (grid_size_ / 2) * resolution_;
    initializePolarGrid(max_radius);
}
bool BevDescriptor::pointToPolar(double x, double y, double z, int& ring_idx, int& sector_idx) const {
    double proj_x, proj_y;

    switch(projection_axis_) {
        case 'x':
            proj_x = y - grid_center_x_;
            proj_y = z - grid_center_y_;
            break;
        case 'y':
            proj_x = x - grid_center_x_;
            proj_y = z - grid_center_y_;
            break;
        case 'z':
        default:
            proj_x = x - grid_center_x_;
            proj_y = y - grid_center_y_;
            break;
    }

    double distance = sqrt(proj_x * proj_x + proj_y * proj_y);

    double angle = atan2(proj_y, proj_x);
    if (angle < 0) angle += 2 * M_PI;

    ring_idx = -1;
    for (int i = 0; i < num_rings; i++) {
        if (distance <= ring_radii[i]) {
            ring_idx = i;
            break;
        }
    }

    if (ring_idx == -1) return false;

    int n_sectors = sectors_per_ring[ring_idx];
    sector_idx = static_cast<int>(angle / (2 * M_PI) * n_sectors) % n_sectors;

    return true;
}
Eigen::Vector2d BevDescriptor::polarToPoint(int ring_idx, int sector_idx, double angle_offset) const {
    if (ring_idx < 0 || ring_idx >= num_rings) {
        return Eigen::Vector2d(grid_center_x_, grid_center_y_);
    }

    int n_sectors = sectors_per_ring[ring_idx];
    if (sector_idx < 0 || sector_idx >= n_sectors) {
        sector_idx = 0;
    }

    double outer_radius = ring_radii[ring_idx];
    double inner_radius = (ring_idx > 0) ? ring_radii[ring_idx - 1] : 0;
    double radius = (inner_radius + outer_radius) / 2;

    double angle = (sector_idx + 0.5) * (2 * M_PI / n_sectors) + angle_offset;

    double x = grid_center_x_ + radius * cos(angle);
    double y = grid_center_y_ + radius * sin(angle);

    return Eigen::Vector2d(x, y);
}

void BevDescriptor::generateFromLidar(const PointCloudXYZI::Ptr& lidar_scan) {
    initializeBevMaps(resolution_, grid_size_);

    for (int r = 0; r < num_rings; r++) {
        for (int s = 0; s < sectors_per_ring[r]; s++) {
            polar_grid[r][s].resetGeometricData();
        }
    }
    if (lidar_scan->empty()) {
        grid_center_x_ = 0.0;
        grid_center_y_ = 0.0;
    } else {
        double sum_x = 0.0, sum_y = 0.0, sum_z = 0.0;
        int num_points = 0;

        for (const auto &point : lidar_scan->points) {
            sum_x += point.x;
            sum_y += point.y;
            sum_z += point.z;
            num_points++;
        }

        switch(projection_axis_) {
            case 'x':
                grid_center_x_ = sum_y / num_points;
                grid_center_y_ = sum_z / num_points;
                break;
            case 'y':
                grid_center_x_ = sum_x / num_points;
                grid_center_y_ = sum_z / num_points;
                break;
            case 'z':
            default:
                grid_center_x_ = sum_x / num_points;
                grid_center_y_ = sum_y / num_points;
                break;
        }
    }

    pose_centroid_ = Eigen::Vector2d(grid_center_x_, grid_center_y_);

    int points_in_grid = 0;
    int points_in_polar = 0;

    for (const auto &point: lidar_scan->points) {
        double height_value;
        switch(projection_axis_) {
            case 'x': height_value = point.x; break;
            case 'y': height_value = point.y; break;
            case 'z':
            default: height_value = point.z; break;
        }

        int grid_x, grid_y;
        if (pointToGrid(point.x, point.y, point.z, grid_x, grid_y)) {
            points_in_grid++;
            float &height = bev_height_map_.at<float>(grid_y, grid_x);
            height = std::max(height, (float)height_value);
            float &intensity = bev_intensity_map_.at<float>(grid_y, grid_x);
            float &density = bev_density_map_.at<float>(grid_y, grid_x);

            if (density > 0) {
                intensity = (intensity * density + point.intensity) / (density + 1);
            } else {
                intensity = point.intensity;
            }
            density += 1.0f;
        }

        int ring_idx, sector_idx;
        if (pointToPolar(point.x, point.y, point.z, ring_idx, sector_idx)) {
            points_in_polar++;
            RingSector &cell = polar_grid[ring_idx][sector_idx];

            cell.addPoint(height_value, point.intensity);
        }
    }

    BEV_LOG_INFO("LiDAR points processed: %d/%zu in grid, %d/%zu in polar grid",
             points_in_grid, lidar_scan->points.size(),
             points_in_polar, lidar_scan->points.size());

    extractPolarFeatures();
}

void BevDescriptor::extractPolarFeatures() {
    computeRingSignatures();
}

void BevDescriptor::computeRingSignatures() {
    for (int r = 0; r < num_rings; r++) {
        RingSignature &sig = ring_signatures[r];
        sig = RingSignature();

        std::vector<float> sector_heights;

        int total_points = 0;
        float height_sum = 0;
        float intensity_sum = 0;
        float height_var_sum = 0;

        float r_sum = 0, g_sum = 0, b_sum = 0;
        int total_color_points = 0;

        int max_points_sector = 0;
        int max_points = 0;

        for (int s = 0; s < sectors_per_ring[r]; s++) {
            const RingSector &cell = polar_grid[r][s];
            if (cell.point_count > 0) {
                float avg_height = cell.getMeanHeight();
                float avg_intensity = cell.getMeanIntensity();
                float cell_height_var = cell.getHeightVariance();

                sector_heights.push_back(avg_height);

                height_sum += avg_height;
                intensity_sum += avg_intensity;
                height_var_sum += cell_height_var;

                total_points += cell.point_count;

                if (cell.point_count > max_points) {
                    max_points = cell.point_count;
                    max_points_sector = s;
                }

                if (cell.color_point_count > 0) {
                    r_sum += cell.getMeanR() * cell.color_point_count;
                    g_sum += cell.getMeanG() * cell.color_point_count;
                    b_sum += cell.getMeanB() * cell.color_point_count;
                    total_color_points += cell.color_point_count;
                }
            }
        }

        int valid_sectors = sector_heights.size();
        if (valid_sectors > 0) {
            sig.mean_height = height_sum / valid_sectors;
            sig.mean_intensity = intensity_sum / valid_sectors;
            sig.height_variance = height_var_sum / valid_sectors;

            if (valid_sectors > 1) {
                float sector_sum_sq_diff = 0;
                for (float h : sector_heights) {
                    float diff = h - sig.mean_height;
                    sector_sum_sq_diff += diff * diff;
                }
                sig.sector_variance = sector_sum_sq_diff / valid_sectors;
            }

            float ring_area = M_PI * (ring_radii[r] * ring_radii[r] -
                                      ((r > 0) ? ring_radii[r-1] * ring_radii[r-1] : 0));
            sig.point_density = total_points / ring_area;

            sig.dominant_feature_idx = max_points_sector;
            sig.feature_strength = (float)max_points / total_points;

            if (total_color_points > 0) {
                sig.mean_r = r_sum / total_color_points;
                sig.mean_g = g_sum / total_color_points;
                sig.mean_b = b_sum / total_color_points;
            } else {
                sig.mean_r = sig.mean_g = sig.mean_b = 0;
            }
        }
    }
}

double LoopDetector::computeLidarSimilarity(
        const std::shared_ptr<BevDescriptor>& current_descriptor,
        const std::shared_ptr<BevDescriptor>& candidate_descriptor) const {

    if (!current_descriptor || !candidate_descriptor) {
        BEV_LOG_ERROR("Invalid BEV descriptors for similarity computation");
        return 0.0;
    }

    double polar_score = matchPolarFeatures(
            current_descriptor->ring_signatures,
            candidate_descriptor->ring_signatures);

    return polar_score;
}
void BevDescriptor::processColoredPointCloud(const PointCloudXYZRGB::Ptr& colored_cloud) {

    if (!colored_cloud || colored_cloud->empty()) {
        BEV_LOG_WARN("Empty colored point cloud provided for texture processing");
        return;
    }

    if (bev_color_map_.empty()) {
        bev_color_map_ = cv::Mat::zeros(grid_size_, grid_size_, CV_8UC3);
    }

    for (int r = 0; r < num_rings; r++) {
        for (int s = 0; s < sectors_per_ring[r]; s++) {
            RingSector& cell = polar_grid[r][s];
            cell.r_sum = cell.g_sum = cell.b_sum = 0;
            cell.color_point_count = 0;
        }
    }

    int points_in_polar = 0;
    int valid_color_points = 0;
    int black_points = 0;

    for (const auto& point : colored_cloud->points) {
        if (point.r == 0 && point.g == 0 && point.b == 0) {
            black_points++;
            continue;
        }

        valid_color_points++;

        int ring_idx, sector_idx;
        if (pointToPolar(point.x, point.y, point.z, ring_idx, sector_idx)) {
            points_in_polar++;
            RingSector& cell = polar_grid[ring_idx][sector_idx];
            cell.addColorPoint(point.r, point.g, point.b);
            int grid_x, grid_y;
            if (pointToGrid(point.x, point.y, point.z, grid_x, grid_y)) {
                cv::Vec3b color(point.b, point.g, point.r);
                cv::Vec3b& bev_color = bev_color_map_.at<cv::Vec3b>(grid_y, grid_x);
                if (bev_color == cv::Vec3b(0, 0, 0)) {
                    bev_color = color;
                } else {
                    bev_color = (bev_color + color) / 2;
                }
            }
        }
    }

    computeRingSignatures();

    BEV_LOG_INFO("Colored cloud projected: %d points in polar grid (%d valid, %d black)",
             points_in_polar, valid_color_points, black_points);
}

double LoopDetector::matchPolarFeatures(
        const std::vector<RingSignature>& signatures1,
        const std::vector<RingSignature>& signatures2) const {

    if (signatures1.empty() || signatures2.empty()) {
        return 0.0;
    }

    double total_similarity = 0.0;
    int matched_rings = 0;

    for (size_t i = 0; i < signatures1.size(); i++) {
        if (signatures1[i].point_density < 0.1) continue;

        double best_match_score = 0.0;

        for (size_t j = 0; j < signatures2.size(); j++) {
            if (signatures2[j].point_density < 0.1) continue;

            double height_diff = std::abs(signatures1[i].mean_height - signatures2[j].mean_height);
            double var_diff = std::abs(signatures1[i].height_variance - signatures2[j].height_variance);
            double intensity_diff = std::abs(signatures1[i].mean_intensity - signatures2[j].mean_intensity);
            double density_ratio = std::min(signatures1[i].point_density, signatures2[j].point_density) /
                                   std::max(signatures1[i].point_density, signatures2[j].point_density);
            double roughness_diff = std::abs(signatures1[i].sector_variance - signatures2[j].sector_variance);

            double height_sim = std::exp(-height_diff / 0.5);
            double var_sim = std::exp(-var_diff / 0.25);
            double intensity_sim = std::exp(-intensity_diff / 50.0);
            double roughness_sim = std::exp(-roughness_diff / 0.2);

            double match_score = 0.35 * height_sim +
                                 0.25 * var_sim +
                                 0.15 * intensity_sim +
                                 0.25 * density_ratio +
                                 0.2 * roughness_sim;

            match_score = std::min(1.0, match_score);

            best_match_score = std::max(best_match_score, match_score);
        }

        double threshold = 0.25;

        if (best_match_score > threshold) {
            total_similarity += best_match_score;
            matched_rings++;
        }
    }

    return (matched_rings > 0) ? (total_similarity / matched_rings) : 0.0;
}

cv::Mat BevDescriptor::getPolarGridImage() const {
    cv::Mat polar_img = cv::Mat(grid_size_, grid_size_, CV_8UC3, cv::Scalar(255, 255, 255));

    int center_x = grid_size_ / 2;
    int center_y = grid_size_ / 2;

    float min_height = std::numeric_limits<float>::max();
    float max_height = -std::numeric_limits<float>::max();
    float min_intensity = std::numeric_limits<float>::max();
    float max_intensity = -std::numeric_limits<float>::max();

    int valid_sectors = 0;

    for (int r = 0; r < num_rings; r++) {
        for (int s = 0; s < sectors_per_ring[r]; s++) {
            const RingSector &cell = polar_grid[r][s];
            if (cell.point_count > 0) {
                valid_sectors++;
                float avg_height = cell.height_sum / cell.point_count;
                float avg_intensity = cell.intensity_sum / cell.point_count;

                min_height = std::min(min_height, avg_height);
                max_height = std::max(max_height, avg_height);
                min_intensity = std::min(min_intensity, avg_intensity);
                max_intensity = std::max(max_intensity, avg_intensity);
            }
        }
    }

    if (valid_sectors == 0) {
        for (int r = 0; r < num_rings; r++) {
            int radius_px = static_cast<int>(ring_radii[r] / resolution_);
            cv::circle(polar_img, cv::Point(center_x, center_y), radius_px, cv::Scalar(100, 100, 100), 1);
        }
        cv::rotate(polar_img, polar_img, cv::ROTATE_180);
        return polar_img;
    }

    float height_range = max_height - min_height;
    if (height_range < 0.1f) {
        height_range = 0.1f;
        max_height = min_height + height_range;
    }

    const int num_bins = 20;
    std::vector<float> histogram(num_bins, 0);
    std::vector<float> bin_edges(num_bins + 1);

    for (int i = 0; i <= num_bins; i++) {
        bin_edges[i] = min_height + (i * height_range / num_bins);
    }

    for (int r = 0; r < num_rings; r++) {
        for (int s = 0; s < sectors_per_ring[r]; s++) {
            const RingSector &cell = polar_grid[r][s];
            if (cell.point_count > 0) {
                float avg_height = cell.height_sum / cell.point_count;
                int bin = std::min(num_bins - 1, static_cast<int>((avg_height - min_height) / height_range * num_bins));
                histogram[bin]++;
            }
        }
    }

    std::vector<float> cumulative_hist(num_bins);
    cumulative_hist[0] = histogram[0];
    for (int i = 1; i < num_bins; i++) {
        cumulative_hist[i] = cumulative_hist[i-1] + histogram[i];
    }

    if (valid_sectors > 0) {
        for (int i = 0; i < num_bins; i++) {
            cumulative_hist[i] /= valid_sectors;
        }
    }

    for (int r = 0; r < num_rings; r++) {
        int radius_px = static_cast<int>(ring_radii[r] / resolution_);
        cv::circle(polar_img, cv::Point(center_x, center_y), radius_px, cv::Scalar(120, 120, 120), 1);
    }

    for (int r = 0; r < num_rings; r++) {
        float inner_radius = (r > 0) ? ring_radii[r-1] : 0;
        float outer_radius = ring_radii[r];
        int inner_radius_px = static_cast<int>(inner_radius / resolution_);
        int outer_radius_px = static_cast<int>(outer_radius / resolution_);

        for (int s = 0; s < sectors_per_ring[r]; s++) {
            const RingSector &cell = polar_grid[r][s];

            if (cell.point_count == 0) continue;

            float angle_start = s * (2 * M_PI / sectors_per_ring[r]);
            float angle_end = (s + 1) * (2 * M_PI / sectors_per_ring[r]);

            float avg_height = cell.height_sum / cell.point_count;

            int bin = std::min(num_bins - 1, static_cast<int>((avg_height - min_height) / height_range * num_bins));

            float norm_height = cumulative_hist[bin];

            norm_height = pow(norm_height, 0.7);

            norm_height = std::max(0.0f, std::min(1.0f, norm_height));

            cv::Scalar cell_color;

            if (norm_height < 0.25) {
                float t = norm_height / 0.25f;
                cell_color = cv::Scalar(255 * (0.25 + 0.1 * t), 0, 255 * (0.1 + 0.4 * t));
            } else if (norm_height < 0.5) {
                float t = (norm_height - 0.25f) / 0.25f;
                cell_color = cv::Scalar(255 * (0.35 - 0.35 * t), 255 * (0.1 * t), 255 * (0.5 - 0.3 * t));
            } else if (norm_height < 0.75) {
                float t = (norm_height - 0.5f) / 0.25f;
                cell_color = cv::Scalar(0, 255 * (0.1 + 0.7 * t), 255 * (0.2 + 0.6 * t));
            } else {
                float t = (norm_height - 0.75f) / 0.25f;
                cell_color = cv::Scalar(255 * (0.2 * t), 255 * (0.8 + 0.2 * t), 255 * (0.8 + 0.2 * t));
            }

            std::vector<cv::Point> sector_points;
            const int num_arc_points = 8;

            for (int i = 0; i <= num_arc_points; i++) {
                float angle = angle_start + (angle_end - angle_start) * i / num_arc_points;
                int x = center_x + static_cast<int>(inner_radius_px * cos(angle));
                int y = center_y + static_cast<int>(inner_radius_px * sin(angle));
                sector_points.push_back(cv::Point(x, y));
            }

            for (int i = num_arc_points; i >= 0; i--) {
                float angle = angle_start + (angle_end - angle_start) * i / num_arc_points;
                int x = center_x + static_cast<int>(outer_radius_px * cos(angle));
                int y = center_y + static_cast<int>(outer_radius_px * sin(angle));
                sector_points.push_back(cv::Point(x, y));
            }

            if (!sector_points.empty()) {
                cv::fillConvexPoly(polar_img, sector_points, cell_color);
            }

            cv::line(polar_img,
                     cv::Point(center_x + inner_radius_px * cos(angle_start),
                               center_y + inner_radius_px * sin(angle_start)),
                     cv::Point(center_x + outer_radius_px * cos(angle_start),
                               center_y + outer_radius_px * sin(angle_start)),
                     cv::Scalar(80, 80, 80), 1);
        }
    }

    for (int r = 0; r < num_rings; r++) {
        const RingSignature &sig = ring_signatures[r];

        if (sig.point_density < 0.1) continue;

        float radius = (r > 0) ? (ring_radii[r] + ring_radii[r-1])/2 : ring_radii[r]/2;
        float angle = (sig.dominant_feature_idx + 0.5) * (2 * M_PI / sectors_per_ring[r]);

        int feature_x = center_x + static_cast<int>((radius / resolution_) * cos(angle));
        int feature_y = center_y + static_cast<int>((radius / resolution_) * sin(angle));

        int circle_radius = static_cast<int>(5 * sig.feature_strength);
        cv::circle(polar_img, cv::Point(feature_x, feature_y), circle_radius,
                   cv::Scalar(0, 255, 255), -1);

        cv::circle(polar_img, cv::Point(feature_x, feature_y), 2,
                   cv::Scalar(0, 0, 0), -1);
    }

    cv::rotate(polar_img, polar_img, cv::ROTATE_180);
    return polar_img;
}

double BevDescriptor::computeBEVGeometricEntropy() const {
    if (polar_grid.empty()) {
        return 0.0;
    }

    int total_sectors = 0;
    int occupied_sectors = 0;

    for (int r = 0; r < num_rings; r++) {
        total_sectors += sectors_per_ring[r];
        for (int s = 0; s < sectors_per_ring[r]; s++) {
            if (polar_grid[r][s].point_count > 0) {
                occupied_sectors++;
            }
        }
    }

    if (total_sectors == 0) {
        return 0.0;
    }

    double p_occupied = static_cast<double>(occupied_sectors) / total_sectors;
    double p_empty = 1.0 - p_occupied;

    double entropy = 0.0;

    if (p_occupied > 0 && p_occupied < 1.0) {
        entropy = -p_occupied * std::log(p_occupied) - p_empty * std::log(p_empty);
    }

    double normalized_entropy = entropy / std::log(2.0);

    return normalized_entropy;
}

BevDescriptor::PolarAlign BevDescriptor::polarAlignment(const BevDescriptor& other, bool use_color) const {
    PolarAlign out;
    if (polar_grid.empty() || other.polar_grid.empty()) return out;
    const int nr = std::min(polar_grid.size(), other.polar_grid.size());
    if (nr == 0) return out;

    auto sval = [&](const RingSector& s) -> double {
        if (use_color) {
            if (s.color_point_count <= 0) return 0.0;
            return (s.r_sum + s.g_sum + s.b_sum) / (3.0 * s.color_point_count);
        }
        return (s.point_count > 0 && s.max_height > -FLT_MAX * 0.5f) ? (double)s.max_height : 0.0;
    };

    const int N_THETA = 60;
    std::vector<double> profile;
    profile.reserve(N_THETA);
    for (int t = 0; t < N_THETA; ++t) {
        const double theta = 2.0 * M_PI * t / N_THETA;
        double sim_sum = 0.0, w_sum = 0.0;
        for (int r = 0; r < nr; ++r) {
            const auto& a = polar_grid[r];
            const auto& b = other.polar_grid[r];
            const int S = (int)a.size();
            if (S == 0 || (int)b.size() != S) continue;
            const int shift = ((int)std::lround(theta * S / (2.0 * M_PI)) % S + S) % S;
            double dot = 0.0, na = 0.0, nb = 0.0;
            for (int s = 0; s < S; ++s) {
                const double va = sval(a[s]);
                const double vb = sval(b[(s + shift) % S]);
                dot += va * vb; na += va * va; nb += vb * vb;
            }
            if (na > 1e-9 && nb > 1e-9) {
                sim_sum += dot / std::sqrt(na * nb);
                w_sum += 1.0;
            }
        }
        if (w_sum > 0.0) profile.push_back(sim_sum / w_sum);
    }
    if (profile.empty()) return out;

    double peak = -1e9, mean = 0.0;
    for (double v : profile) { peak = std::max(peak, v); mean += v; }
    mean /= profile.size();
    out.peak  = std::max(0.0, std::min(1.0, peak));
    out.sharp = std::max(0.0, peak - mean);
    return out;
}

BevDescriptor::PolarAlignCurves BevDescriptor::polarAlignmentCurves(const BevDescriptor& other, int n_theta) const {
    PolarAlignCurves out;
    out.n_theta = n_theta;
    out.profile_str.assign(n_theta, 0.0);
    out.profile_col_gray.assign(n_theta, 0.0);
    out.profile_rgb3_cos.assign(n_theta, 0.0);
    out.profile_rgb3_mask.assign(n_theta, 0.0);
    out.profile_rgb3_mraw.assign(n_theta, 0.0);
    out.profile_rgb3_opp.assign(n_theta, 0.0);
    out.profile_g0.assign(n_theta, 0.0);
    out.profile_g1.assign(n_theta, 0.0);
    out.profile_g2.assign(n_theta, 0.0);
    out.profile_g3.assign(n_theta, 0.0);
    out.profile_g4.assign(n_theta, 0.0);
    out.profile_g6.assign(n_theta, 0.0);
    out.profile_pert_scale.assign(n_theta, 0.0);
    out.profile_pert_add.assign(n_theta, 0.0);
    out.profile_pert_wb.assign(n_theta, 0.0);
    out.profile_rgb_sim.assign(n_theta, 0.0);
    out.profile_chroma.assign(n_theta, 0.0);
    out.profile_rgb_iou.assign(n_theta, 0.0);
    out.profile_int.assign(n_theta, 0.0);

    if (polar_grid.empty() || other.polar_grid.empty()) return out;
    const int nr = static_cast<int>(std::min(polar_grid.size(), other.polar_grid.size()));
    if (nr == 0) return out;

    for (int r = 0; r < nr; ++r) {
        const auto& a = polar_grid[r];
        const auto& b = other.polar_grid[r];
        const int S = static_cast<int>(a.size());
        if (S == 0 || static_cast<int>(b.size()) != S) continue;
        bool qa_str = false, qb_str = false, qa_col = false, qb_col = false;
        for (int s = 0; s < S; ++s) {
            if (a[s].point_count > 0) {
                out.occupied_sectors_q++;
                if (a[s].max_height > -FLT_MAX * 0.5f && std::abs(a[s].max_height) > 1e-6f) qa_str = true;
            }
            if (b[s].point_count > 0) {
                out.occupied_sectors_c++;
                if (b[s].max_height > -FLT_MAX * 0.5f && std::abs(b[s].max_height) > 1e-6f) qb_str = true;
            }
            if (a[s].color_point_count > 0) { out.colored_sectors_q++; qa_col = true; }
            if (b[s].color_point_count > 0) { out.colored_sectors_c++; qb_col = true; }
        }
        if (qa_str && qb_str) out.valid_rings_str++;
        if (qa_col && qb_col) out.valid_rings_col++;
    }

    auto str_val = [](const RingSector& s) -> double {
        return (s.point_count > 0 && s.max_height > -FLT_MAX * 0.5f) ? static_cast<double>(s.max_height) : 0.0;
    };
    auto gray_val = [](const RingSector& s) -> double {
        return (s.color_point_count > 0) ? (s.r_sum + s.g_sum + s.b_sum) / (3.0 * s.color_point_count) : 0.0;
    };
    auto int_val = [](const RingSector& s) -> double {
        return (s.point_count > 0) ? static_cast<double>(s.intensity_sum / s.point_count) : 0.0;
    };

    for (int t = 0; t < n_theta; ++t) {
        const double theta = 2.0 * M_PI * t / n_theta;
        double sum_str = 0.0, w_str = 0.0;
        double sum_gray = 0.0, w_gray = 0.0;
        double sum_rgb3 = 0.0, w_rgb3 = 0.0;
        double sum_mask = 0.0, w_mask = 0.0;
        double sum_mraw = 0.0, w_mraw = 0.0;
        double sum_opp = 0.0, w_opp = 0.0;
        constexpr double kGammas[6] = {0.0, 1.0, 2.0, 3.0, 4.0, 6.0};
        double sum_g[6] = {0}, w_g[6] = {0};
        double sum_ps = 0.0, w_ps = 0.0, sum_pa = 0.0, w_pa = 0.0, sum_pw = 0.0, w_pw = 0.0;
        double sum_int = 0.0, w_int = 0.0;
        double sum_rgb = 0.0, sum_chr = 0.0;
        int mut_col = 0, union_col = 0;

        constexpr double kInvSqrt3 = 0.5773502691896258;
        constexpr double kInvSqrt2 = 0.7071067811865475;
        constexpr double kInvSqrt6 = 0.4082482904638630;
        constexpr double kG3Sq = 9.0;

        for (int r = 0; r < nr; ++r) {
            const auto& a = polar_grid[r];
            const auto& b = other.polar_grid[r];
            const int S = static_cast<int>(a.size());
            if (S == 0 || static_cast<int>(b.size()) != S) continue;
            const int shift = ((int)std::lround(theta * S / (2.0 * M_PI)) % S + S) % S;

            double ds = 0, nas = 0, nbs = 0;
            double dg = 0, nag = 0, nbg = 0;
            double drgb = 0, nargb = 0, nbrgb = 0;
            double dm = 0, nam = 0, nbm = 0;
            int mut_r = 0, union_r = 0;
            double dopp = 0, naopp = 0, nbopp = 0;
            double dL = 0, naL = 0, nbL = 0, dC = 0, naC = 0, nbC = 0;
            double d_ps = 0, nb_ps = 0, d_pa = 0, nb_pa = 0, d_pw = 0, nb_pw = 0;
            double di = 0, nai = 0, nbi = 0;

            for (int s = 0; s < S; ++s) {
                const auto& ca = a[s];
                const auto& cb = b[(s + shift) % S];

                const double vas = str_val(ca), vbs = str_val(cb);
                ds += vas * vbs; nas += vas * vas; nbs += vbs * vbs;

                const double vag = gray_val(ca), vbg = gray_val(cb);
                dg += vag * vbg; nag += vag * vag; nbg += vbg * vbg;

                const double vai = int_val(ca), vbi = int_val(cb);
                di += vai * vbi; nai += vai * vai; nbi += vbi * vbi;

                const bool ha = ca.color_point_count > 0;
                const bool hb = cb.color_point_count > 0;
                const double ra = ha ? (ca.r_sum / ca.color_point_count) : 0.0;
                const double ga = ha ? (ca.g_sum / ca.color_point_count) : 0.0;
                const double ba = ha ? (ca.b_sum / ca.color_point_count) : 0.0;
                const double rb = hb ? (cb.r_sum / cb.color_point_count) : 0.0;
                const double gb = hb ? (cb.g_sum / cb.color_point_count) : 0.0;
                const double bb = hb ? (cb.b_sum / cb.color_point_count) : 0.0;

                drgb += ra * rb + ga * gb + ba * bb;
                nargb += ra * ra + ga * ga + ba * ba;
                nbrgb += rb * rb + gb * gb + bb * bb;

                const double la = (ra + ga + ba) * kInvSqrt3;
                const double c1a = (ra - ga) * kInvSqrt2;
                const double c2a = (ra + ga - 2.0 * ba) * kInvSqrt6;
                const double lb = (rb + gb + bb) * kInvSqrt3;
                const double c1b = (rb - gb) * kInvSqrt2;
                const double c2b = (rb + gb - 2.0 * bb) * kInvSqrt6;
                dL += la * lb; naL += la * la; nbL += lb * lb;
                dC += c1a * c1b + c2a * c2b;
                naC += c1a * c1a + c2a * c2a;
                nbC += c1b * c1b + c2b * c2b;

                auto accumPert = [&](double pr, double pg, double pb, double& d_out, double& nb_out) {
                    const double pl = (pr + pg + pb) * kInvSqrt3;
                    const double pc1 = (pr - pg) * kInvSqrt2;
                    const double pc2 = (pr + pg - 2.0 * pb) * kInvSqrt6;
                    d_out += la * pl + kG3Sq * (c1a * pc1 + c2a * pc2);
                    nb_out += pl * pl + kG3Sq * (pc1 * pc1 + pc2 * pc2);
                };
                if (hb) {
                    accumPert(0.6 * rb, 0.6 * gb, 0.6 * bb, d_ps, nb_ps);
                    accumPert(std::min(255.0, rb + 30.0), std::min(255.0, gb + 30.0), std::min(255.0, bb + 30.0), d_pa, nb_pa);
                    accumPert(std::min(255.0, 1.15 * rb), gb, 0.85 * bb, d_pw, nb_pw);
                }

                const double o1a = (ra + ga + ba) / 3.0, o2a = 2.0 * (ra - ga), o3a = 2.0 * (0.5 * (ra + ga) - ba);
                const double o1b = (rb + gb + bb) / 3.0, o2b = 2.0 * (rb - gb), o3b = 2.0 * (0.5 * (rb + gb) - bb);
                dopp += o1a * o1b + o2a * o2b + o3a * o3b;
                naopp += o1a * o1a + o2a * o2a + o3a * o3a;
                nbopp += o1b * o1b + o2b * o2b + o3b * o3b;

                if (ha || hb) { union_col++; union_r++; }
                if (ha && hb) {
                    dm += ra * rb + ga * gb + ba * bb;
                    nam += ra * ra + ga * ga + ba * ba;
                    nbm += rb * rb + gb * gb + bb * bb;
                    mut_r++;

                    const double l1 = (std::abs(ra - rb) + std::abs(ga - gb) + std::abs(ba - bb)) / 3.0;
                    sum_rgb += std::exp(-l1 / 40.0);

                    const double sa = ra + ga + ba + 1e-6;
                    const double sb = rb + gb + bb + 1e-6;
                    const double chr_l1 = std::abs(ra / sa - rb / sb) +
                                          std::abs(ga / sa - gb / sb) +
                                          std::abs(ba / sa - bb / sb);
                    sum_chr += std::exp(-chr_l1 / 0.15);
                    mut_col++;
                }
            }
            if (nas > 1e-9 && nbs > 1e-9) { sum_str += ds / std::sqrt(nas * nbs); w_str += 1.0; }
            if (nag > 1e-9 && nbg > 1e-9) { sum_gray += dg / std::sqrt(nag * nbg); w_gray += 1.0; }
            if (nargb > 1e-9 && nbrgb > 1e-9) { sum_rgb3 += drgb / std::sqrt(nargb * nbrgb); w_rgb3 += 1.0; }
            for (int gi = 0; gi < 6; ++gi) {
                const double g2 = kGammas[gi] * kGammas[gi];
                const double na_g = naL + g2 * naC;
                const double nb_g = nbL + g2 * nbC;
                if (na_g > 1e-9 && nb_g > 1e-9) {
                    sum_g[gi] += (dL + g2 * dC) / std::sqrt(na_g * nb_g);
                    w_g[gi] += 1.0;
                }
            }
            const double na_g3 = naL + kG3Sq * naC;
            if (na_g3 > 1e-9 && nb_ps > 1e-9) { sum_ps += d_ps / std::sqrt(na_g3 * nb_ps); w_ps += 1.0; }
            if (na_g3 > 1e-9 && nb_pa > 1e-9) { sum_pa += d_pa / std::sqrt(na_g3 * nb_pa); w_pa += 1.0; }
            if (na_g3 > 1e-9 && nb_pw > 1e-9) { sum_pw += d_pw / std::sqrt(na_g3 * nb_pw); w_pw += 1.0; }
            if (union_r > 0) {
                const double ov_r = static_cast<double>(mut_r) / union_r;
                if (mut_r >= 2 && nam > 1e-9 && nbm > 1e-9) {
                    const double cm = dm / std::sqrt(nam * nbm);
                    sum_mraw += cm; w_mraw += 1.0;
                    sum_mask += cm * ov_r; w_mask += 1.0;
                } else {
                    w_mask += 1.0;
                }
            }
            if (naopp > 1e-9 && nbopp > 1e-9) { sum_opp += dopp / std::sqrt(naopp * nbopp); w_opp += 1.0; }
            if (nai > 1e-9 && nbi > 1e-9) { sum_int += di / std::sqrt(nai * nbi); w_int += 1.0; }
        }
        if (w_str > 0.0) out.profile_str[t] = sum_str / w_str;
        if (w_gray > 0.0) out.profile_col_gray[t] = sum_gray / w_gray;
        if (w_rgb3 > 0.0) out.profile_rgb3_cos[t] = sum_rgb3 / w_rgb3;
        if (w_g[0] > 0.0) out.profile_g0[t] = sum_g[0] / w_g[0];
        if (w_g[1] > 0.0) out.profile_g1[t] = sum_g[1] / w_g[1];
        if (w_g[2] > 0.0) out.profile_g2[t] = sum_g[2] / w_g[2];
        if (w_g[3] > 0.0) out.profile_g3[t] = sum_g[3] / w_g[3];
        if (w_g[4] > 0.0) out.profile_g4[t] = sum_g[4] / w_g[4];
        if (w_g[5] > 0.0) out.profile_g6[t] = sum_g[5] / w_g[5];
        if (w_ps > 0.0) out.profile_pert_scale[t] = sum_ps / w_ps;
        if (w_pa > 0.0) out.profile_pert_add[t] = sum_pa / w_pa;
        if (w_pw > 0.0) out.profile_pert_wb[t] = sum_pw / w_pw;
        if (w_mask > 0.0) out.profile_rgb3_mask[t] = sum_mask / w_mask;
        if (w_mraw > 0.0) out.profile_rgb3_mraw[t] = sum_mraw / w_mraw;
        if (w_opp > 0.0) out.profile_rgb3_opp[t] = sum_opp / w_opp;
        if (w_int > 0.0) out.profile_int[t] = sum_int / w_int;
        if (mut_col >= 3) {
            out.profile_rgb_sim[t] = sum_rgb / mut_col;
            out.profile_chroma[t] = sum_chr / mut_col;
        }
        if (union_col > 0) {
            out.profile_rgb_iou[t] = static_cast<double>(mut_col) / union_col;
        }
    }
    return out;
}

BevDescriptor::CompactEvidence BevDescriptor::computeCompactEvidence(
        const BevDescriptor& other, double gamma_c, int n_theta) const {
    CompactEvidence ev;
    if (polar_grid.empty() || other.polar_grid.empty() || n_theta <= 0) return ev;
    const int nr = static_cast<int>(std::min(polar_grid.size(), other.polar_grid.size()));
    if (nr == 0) return ev;

    constexpr double kInvSqrt3 = 0.5773502691896258;
    constexpr double kInvSqrt2 = 0.7071067811865475;
    constexpr double kInvSqrt6 = 0.4082482904638630;
    const double g2 = gamma_c * gamma_c;

    for (int r = 0; r < nr; ++r) {
        const auto& a = polar_grid[r];
        const auto& b = other.polar_grid[r];
        const int S = static_cast<int>(a.size());
        if (S == 0 || static_cast<int>(b.size()) != S) continue;
        bool qa = false, qb = false;
        for (int s = 0; s < S; ++s) {
            if (a[s].color_point_count > 0) qa = true;
            if (b[s].color_point_count > 0) qb = true;
        }
        if (qa && qb) ev.valid_rings_col++;
    }
    const bool col_active = (ev.valid_rings_col >= 3);

    std::vector<double> p_str(n_theta, 0.0), p_col(n_theta, 0.0), iou_col(n_theta, 0.0);
    std::vector<int> n_ov_str(n_theta, 0), n_ov_col(n_theta, 0);
    for (int t = 0; t < n_theta; ++t) {
        const double theta = 2.0 * M_PI * t / n_theta;
        double sum_s = 0.0, ws = 0.0, sum_c = 0.0, wc = 0.0;
        int ov_s = 0, ov_c = 0, un_c = 0;
        for (int r = 0; r < nr; ++r) {
            const auto& a = polar_grid[r];
            const auto& b = other.polar_grid[r];
            const int S = static_cast<int>(a.size());
            if (S == 0 || static_cast<int>(b.size()) != S) continue;
            const int shift = ((int)std::lround(theta * S / (2.0 * M_PI)) % S + S) % S;
            double ds = 0, nas = 0, nbs = 0;
            double dL = 0, naL = 0, nbL = 0, dC = 0, naC = 0, nbC = 0;
            for (int s = 0; s < S; ++s) {
                const auto& ca = a[s];
                const auto& cb = b[(s + shift) % S];
                if (ca.point_count > 0 && cb.point_count > 0) ov_s++;
                const double vas = (ca.point_count > 0 && ca.max_height > -FLT_MAX * 0.5f) ? (double)ca.max_height : 0.0;
                const double vbs = (cb.point_count > 0 && cb.max_height > -FLT_MAX * 0.5f) ? (double)cb.max_height : 0.0;
                ds += vas * vbs; nas += vas * vas; nbs += vbs * vbs;
                if (col_active) {
                    const bool ha = (ca.color_point_count > 0);
                    const bool hb = (cb.color_point_count > 0);
                    if (ha || hb) un_c++;
                    if (ha && hb) ov_c++;
                    const double ra = ha ? ca.r_sum / ca.color_point_count : 0.0;
                    const double ga = ha ? ca.g_sum / ca.color_point_count : 0.0;
                    const double ba = ha ? ca.b_sum / ca.color_point_count : 0.0;
                    const double rb = hb ? cb.r_sum / cb.color_point_count : 0.0;
                    const double gb = hb ? cb.g_sum / cb.color_point_count : 0.0;
                    const double bb = hb ? cb.b_sum / cb.color_point_count : 0.0;
                    const double la = (ra + ga + ba) * kInvSqrt3, lb = (rb + gb + bb) * kInvSqrt3;
                    const double c1a = (ra - ga) * kInvSqrt2, c1b = (rb - gb) * kInvSqrt2;
                    const double c2a = (ra + ga - 2.0 * ba) * kInvSqrt6, c2b = (rb + gb - 2.0 * bb) * kInvSqrt6;
                    dL += la * lb; naL += la * la; nbL += lb * lb;
                    dC += c1a * c1b + c2a * c2b; naC += c1a * c1a + c2a * c2a; nbC += c1b * c1b + c2b * c2b;
                }
            }
            if (nas > 1e-9 && nbs > 1e-9) { sum_s += ds / std::sqrt(nas * nbs); ws += 1.0; }
            if (col_active) {
                const double na_g = naL + g2 * naC, nb_g = nbL + g2 * nbC;
                if (na_g > 1e-9 && nb_g > 1e-9) { sum_c += (dL + g2 * dC) / std::sqrt(na_g * nb_g); wc += 1.0; }
            }
        }
        if (ws > 0.0) p_str[t] = sum_s / ws;
        if (wc > 0.0) p_col[t] = sum_c / wc;
        if (un_c > 0) iou_col[t] = static_cast<double>(ov_c) / un_c;
        n_ov_str[t] = ov_s;
        n_ov_col[t] = ov_c;
    }

    int k_L = 0;
    double max_s = -1e9, max_c = -1e9;
    double sum_s_vis = 0.0, sum_c_vis = 0.0;
    int cnt_s_vis = 0, cnt_c_vis = 0;
    for (int t = 0; t < n_theta; ++t) {
        if (p_str[t] > max_s) { max_s = p_str[t]; k_L = t; }
        if (p_col[t] > max_c) max_c = p_col[t];
        if (n_ov_str[t] > 0) { sum_s_vis += p_str[t]; cnt_s_vis++; }
        if (col_active && n_ov_col[t] > 0) { sum_c_vis += p_col[t]; cnt_c_vis++; }
    }
    const double mean_s = (cnt_s_vis > 0) ? (sum_s_vis / cnt_s_vis) : 0.0;
    const double mean_c = (cnt_c_vis > 0) ? (sum_c_vis / cnt_c_vis) : 0.0;

    const bool str_vis_active = (cnt_s_vis > 0);
    const double w_col = (col_active && cnt_c_vis > 0) ? iou_col[k_L] : 0.0;
    const double alpha = 0.5 * w_col;

    int k_star = k_L;
    double best_j = -1e9;
    for (int t = 0; t < n_theta; ++t) {
        const double aj = (1.0 - alpha) * p_str[t] + alpha * p_col[t];
        if (aj > best_j) { best_j = aj; k_star = t; }
    }

    ev.k_star = k_star;
    const double d_str = str_vis_active ? (p_str[k_star] - mean_s) : 0.0;
    const double d_col = w_col * (p_col[k_star] - mean_c);
    const double h_str = str_vis_active ? std::max(0.0, 1.0 - mean_s) : 0.0;
    const double h_col = w_col * std::max(0.0, 1.0 - mean_c);
    const double conf_s = str_vis_active ? (max_s - p_str[k_star]) : 0.0;
    const double conf_c = w_col * (max_c - p_col[k_star]);
    const double vis_mis = w_col * std::max(0.0, 0.5 - p_col[k_star]);
    ev.a_col_kstar = w_col * p_col[k_star];
    ev.conflict = conf_s + conf_c;
    ev.e_pos = d_str + d_col;
    ev.headroom = h_str + h_col;
    ev.e_neg = ev.conflict + vis_mis;
    return ev;
}

double BevDescriptor::computeBEVGeometricObservability() const {
    if (bev_height_map_.empty() || bev_height_map_.rows < 3 || bev_height_map_.cols < 3) {
        return 0.0;
    }

    cv::Mat grad_x, grad_y;
    cv::Sobel(bev_height_map_, grad_x, CV_32F, 1, 0, 3);
    cv::Sobel(bev_height_map_, grad_y, CV_32F, 0, 1, 3);

    double J11 = 0.0, J12 = 0.0, J22 = 0.0;
    int valid_pixels = 0;

    for (int y = 0; y < grad_x.rows; y++) {
        for (int x = 0; x < grad_x.cols; x++) {
            float gx = grad_x.at<float>(y, x);
            float gy = grad_y.at<float>(y, x);

            if (std::abs(gx) > 1e-6 || std::abs(gy) > 1e-6) {
                J11 += gx * gx;
                J12 += gx * gy;
                J22 += gy * gy;
                valid_pixels++;
            }
        }
    }

    if (valid_pixels < 10) {
        return 0.0;
    }

    J11 /= valid_pixels;
    J12 /= valid_pixels;
    J22 /= valid_pixels;

    double trace = J11 + J22;
    double det = J11 * J22 - J12 * J12;
    double discriminant = trace * trace - 4.0 * det;

    if (discriminant < 0) {
        discriminant = 0;
    }

    double sqrt_disc = std::sqrt(discriminant);
    double lambda1 = (trace + sqrt_disc) / 2.0;
    double lambda2 = (trace - sqrt_disc) / 2.0;

    const double epsilon = 1e-6;
    double D_geom = lambda2 / (lambda1 + epsilon);

    D_geom = std::max(0.0, std::min(1.0, D_geom));

    BEV_LOG_DEBUG("BEV Structure Tensor: λ1=%.4f, λ2=%.4f, D_geom=%.4f (valid_pixels=%d)",
              lambda1, lambda2, D_geom, valid_pixels);

    return D_geom;
}

void BevDescriptor::initializeBevMaps(double resolution, int size) {
    bev_height_map_ = cv::Mat::zeros(size, size, CV_32F);
    bev_intensity_map_ = cv::Mat::zeros(size, size, CV_32F);
    bev_density_map_ = cv::Mat::zeros(size, size, CV_32F);
    bev_visual_feature_map_ = cv::Mat::zeros(size, size, CV_32F);
    bev_color_map_ = cv::Mat::zeros(size, size, CV_8UC3);

    keypoints_.clear();
    descriptors_ = cv::Mat();
    structural_patterns_.clear();
    camera_features_.clear();
    grid_features_.clear();
}

bool BevDescriptor::pointToGrid(double x, double y, double z, int &grid_x, int &grid_y) const {
    double proj_x, proj_y;

    switch(projection_axis_) {
        case 'x':
            proj_x = y - grid_center_x_;
            proj_y = z - grid_center_y_;
            break;
        case 'y':
            proj_x = x - grid_center_x_;
            proj_y = z - grid_center_y_;
            break;
        case 'z':
        default:
            proj_x = x - grid_center_x_;
            proj_y = y - grid_center_y_;
            break;
    }

    double scaled_x = proj_x / resolution_ + grid_size_ / 2;
    double scaled_y = proj_y / resolution_ + grid_size_ / 2;

    grid_x = static_cast<int>(std::floor(scaled_x));
    grid_y = static_cast<int>(std::floor(scaled_y));

    bool in_grid = (grid_x >= 0 && grid_x < grid_size_ && grid_y >= 0 && grid_y < grid_size_);
    return in_grid;
}

LoopDetector::SimilarityDistribution LoopDetector::computeTopNSimilarities(
        const std::shared_ptr<BevDescriptor>& current_descriptor,
        const std::vector<LoopCandidate>& candidates,
        int top_n) const {

    SimilarityDistribution sim_dist;

    if (candidates.empty()) {
        return sim_dist;
    }

    int actual_n = std::min(top_n, static_cast<int>(candidates.size()));

    for (int i = 0; i < actual_n && i < candidates.size(); i++) {
        const auto& candidate = candidates[i];

        if (!candidate.descriptor) {
            continue;
        }

        double lidar_score = computeLidarSimilarity(current_descriptor, candidate.descriptor);

        BevDescriptor::PolarAlign pc = current_descriptor->polarAlignment(*candidate.descriptor, true);
        BevDescriptor::PolarAlign pi = current_descriptor->polarAlignment(*candidate.descriptor, false);

        double visual_score = config_.use_visual_features ? pc.peak : 0.0;

        sim_dist.lidar_scores.push_back(lidar_score);
        sim_dist.visual_scores.push_back(visual_score);
        sim_dist.candidate_ids.push_back(candidate.keyframe_id);
        sim_dist.peak_color.push_back(pc.peak);
        sim_dist.peak_intensity.push_back(pi.peak);
        sim_dist.sharp_color.push_back(pc.sharp);
        sim_dist.sharp_intensity.push_back(pi.sharp);
        if (config_.fusion_mode == 3) {
            auto ce = current_descriptor->computeCompactEvidence(*candidate.descriptor, config_.opp_gamma_c, config_.align_k);
            sim_dist.compact_e_pos.push_back(ce.e_pos);
            sim_dist.compact_e_neg.push_back(ce.e_neg);
            sim_dist.compact_headroom.push_back(ce.headroom);
        } else {
            sim_dist.compact_e_pos.push_back(0.0);
            sim_dist.compact_e_neg.push_back(0.0);
            sim_dist.compact_headroom.push_back(0.0);
        }
    }

    BEV_LOG_INFO("Computed similarity distribution for %zu candidates", sim_dist.lidar_scores.size());

    return sim_dist;
}

double LoopDetector::computeSeparability(
        const std::vector<double>& similarity_scores) const {

    if (similarity_scores.empty()) {
        return 0.0;
    }

    double top1 = -std::numeric_limits<double>::infinity();
    double top2 = -std::numeric_limits<double>::infinity();
    for (double s : similarity_scores) {
        if (s > top1) {
            top2 = top1;
            top1 = s;
        } else if (s > top2) {
            top2 = s;
        }
    }

    if (top1 <= 0.0) {
        return 0.0;
    }

    if (similarity_scores.size() < 2 || !std::isfinite(top2)) {
        return std::max(0.0, std::min(1.0, top1));
    }

    double rho = (top1 - top2) / (top1 + config_.uncertainty_epsilon);
    return std::max(0.0, std::min(1.0, rho));
}

double LoopDetector::fusePairBase(double s_lidar, double s_visual, bool use_visual) const {
    if (!use_visual) {
        return std::max(0.0, std::min(1.0, s_lidar));
    }
    double base = std::max(s_lidar, s_visual) +
                  config_.fusion_agree_bonus * std::min(s_lidar, s_visual);
    return std::max(0.0, std::min(1.0, base));
}

double LoopDetector::fuseGated(double s_lidar, double sharp_color, double sharp_intensity) const {
    double gated = s_lidar * (1.0 + config_.fusion_sharp_gain *
                              (std::max(0.0, sharp_color) + std::max(0.0, sharp_intensity)));
    return std::max(0.0, std::min(1.0, gated));
}

LoopDetector::FusionResult LoopDetector::uncertaintyAwareFusion(
        const SimilarityDistribution& sim_dist,
        double D_geom) const {

    FusionResult result;
    result.fused_score = 0.0;
    result.lidar_weight = 0.0;
    result.visual_weight = 0.0;
    result.lidar_uncertainty = 1.0;
    result.visual_uncertainty = 1.0;
    result.best_candidate_id = -1;

    if (sim_dist.lidar_scores.empty()) {
        BEV_LOG_WARN("Empty similarity distribution for fusion");
        return result;
    }

    const bool use_visual = config_.use_visual_features;
    const size_t n = sim_dist.lidar_scores.size();

    const bool has_geom = (sim_dist.sharp_color.size() == n &&
                           sim_dist.sharp_intensity.size() == n);
    auto sharp_c = [&](size_t i) { return has_geom ? sim_dist.sharp_color[i] : 0.0; };
    auto sharp_i = [&](size_t i) { return has_geom ? sim_dist.sharp_intensity[i] : 0.0; };

    auto scoreCand = [&](size_t i) -> double {
        const double sL = sim_dist.lidar_scores[i];
        if (config_.fusion_mode == 1) {
            return std::max(0.0, std::min(1.0, sL));
        }
        if (config_.fusion_mode == 2) {
            double v = sL * (1.0 + 0.2 * std::max(0.0, sharp_c(i)) + 2.3 * std::max(0.0, sharp_i(i)));
            return std::max(0.0, std::min(1.0, v));
        }
        if (config_.fusion_mode == 3 && sim_dist.compact_e_pos.size() == n && sim_dist.compact_e_neg.size() == n) {
            const double p = std::max(1e-4, std::min(1.0 - 1e-4, sL));
            const double h = (sim_dist.compact_headroom.size() == n) ? sim_dist.compact_headroom[i] : 1.0;
            const double z = std::log(p / (1.0 - p))
                           + config_.gate_lam_pos * (sim_dist.compact_e_pos[i] - config_.gate_q0 * h)
                           - config_.gate_lam_neg * sim_dist.compact_e_neg[i];
            const double zc = std::max(-30.0, std::min(30.0, z));
            return 1.0 / (1.0 + std::exp(-zc));
        }
        return fuseGated(sL, sharp_c(i), sharp_i(i));
    };
    size_t idx_w = 0;
    double base_w = scoreCand(0);
    size_t idx_L = 0, idx_V = 0;
    for (size_t i = 1; i < n; ++i) {
        double b = scoreCand(i);
        if (b > base_w) { base_w = b; idx_w = i; }
        if (sim_dist.lidar_scores[i] > sim_dist.lidar_scores[idx_L]) idx_L = i;
        if (use_visual && sim_dist.visual_scores[i] > sim_dist.visual_scores[idx_V]) idx_V = i;
    }
    result.best_candidate_id = sim_dist.candidate_ids[idx_w];

    const double sL_max = sim_dist.lidar_scores[idx_L];
    const double sV_max = use_visual ? sim_dist.visual_scores[idx_V] : 0.0;
    const int id_L = sim_dist.candidate_ids[idx_L];
    const int id_V = use_visual ? sim_dist.candidate_ids[idx_V] : id_L;

    const double rho_L = computeSeparability(sim_dist.lidar_scores) *
                         std::max(0.0, std::min(1.0, D_geom));
    const double rho_V = use_visual ? computeSeparability(sim_dist.visual_scores) : 0.0;
    result.lidar_uncertainty = 1.0 - rho_L;
    result.visual_uncertainty = 1.0 - rho_V;
    result.lidar_weight = rho_L * sL_max * config_.lidar_confidence_boost;
    result.visual_weight = use_visual ? rho_V * sV_max : 0.0;

    result.fused_score = std::max(0.0, std::min(1.0, base_w));

    BEV_LOG_INFO("Gated Fusion:");
    BEV_LOG_INFO("  LiDAR : s_max=%.3f rho=%.3f id=%d", sL_max, rho_L, id_L);
    BEV_LOG_INFO("  Visual: s_max=%.3f rho=%.3f id=%d", sV_max, rho_V, id_V);
    BEV_LOG_INFO("  winner=%d base=%.3f D_geom=%.3f",
             result.best_candidate_id, base_w, D_geom);
    BEV_LOG_INFO("  Fused score: %.3f (threshold %.3f)",
             result.fused_score, config_.loop_detection_threshold);

    return result;
}

}
}
