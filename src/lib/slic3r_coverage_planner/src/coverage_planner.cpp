//
// Created by Clemens Elflein on 27.08.21.
//
// ROS 2 (rclcpp) port, task-269. The geometry is untouched: every Slic3r call, every
// offset, every resampling step and every ordering decision is the ROS 1 code. The
// deviations are marked PORT-A … PORT-H and listed in README.md; each one is forced by
// ROS 2 (a type, a header, or an API that does not exist), not chosen.
//

// PORT-A: ros/ros.h -> rclcpp. The node keeps the ROS 1 execution model: one single-threaded
// executor, one service callback, so a second caller still waits for the first plan.
#include "rclcpp/rclcpp.hpp"

#include <boost/range/adaptor/reversed.hpp>

#include "ExPolygon.hpp"
#include "Polyline.hpp"
#include "Fill/FillRectilinear.hpp"
#include "Fill/FillConcentric.hpp"


// PORT-B: rosidl generates the interfaces under ::srv and ::msg namespaces. The package,
// service, message and field names are unchanged from the ROS 1 manifest.
#include "slic3r_coverage_planner/srv/plan_path.hpp"
#include "slic3r_coverage_planner/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "Surface.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <Fill/FillPlanePath.hpp>
#include <PerimeterGenerator.hpp>

// PORT-G: header renamed .h -> .hpp in the released tf2_geometry_msgs.
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "ClipperUtils.hpp"
#include "ExtrusionEntityCollection.hpp"

#define DEBUG_AREA

bool visualize_plan;
rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_array_publisher;

// The handler is a plain function in the ROS 1 file and stays one; it needs the node for
// its clock (PORT-F), so the node is held here exactly as the publisher was.
rclcpp::Node::SharedPtr planner_node;

static rclcpp::Logger planner_logger()
{
    return rclcpp::get_logger("coverage_planner");
}

using PlanPathSrv = slic3r_coverage_planner::srv::PlanPath;


void
createMarkers(const PlanPathSrv::Request &planning_request,
              const PlanPathSrv::Response &planning_result,
              visualization_msgs::msg::MarkerArray &markerArray) {

    std::vector<std_msgs::msg::ColorRGBA> colors;

    {
        std_msgs::msg::ColorRGBA color;
        color.r = 1.0;
        color.g = 0.0;
        color.b = 0.0;
        color.a = 1.0;
        colors.push_back(color);
    }
    {
        std_msgs::msg::ColorRGBA color;
        color.r = 0.0;
        color.g = 1.0;
        color.b = 0.0;
        color.a = 1.0;
        colors.push_back(color);
    }
    {
        std_msgs::msg::ColorRGBA color;
        color.r = 0.0;
        color.g = 0.0;
        color.b = 1.0;
        color.a = 1.0;
        colors.push_back(color);
    }
    {
        std_msgs::msg::ColorRGBA color;
        color.r = 1.0;
        color.g = 1.0;
        color.b = 0.0;
        color.a = 1.0;
        colors.push_back(color);
    }
    {
        std_msgs::msg::ColorRGBA color;
        color.r = 1.0;
        color.g = 0.0;
        color.b = 1.0;
        color.a = 1.0;
        colors.push_back(color);
    }
    {
        std_msgs::msg::ColorRGBA color;
        color.r = 0.0;
        color.g = 1.0;
        color.b = 1.0;
        color.a = 1.0;
        colors.push_back(color);
    }
    {
        std_msgs::msg::ColorRGBA color;
        color.r = 1.0;
        color.g = 1.0;
        color.b = 1.0;
        color.a = 1.0;
        colors.push_back(color);
    }

    // Create markers for the input polygon
    {
        // Walk through the paths we send to the navigation stack
        auto &path = planning_request.outline.points;
        // Each group gets a single line strip as marker
        visualization_msgs::msg::Marker marker;

        marker.header.frame_id = "map";
        marker.ns = "mower_map_service_lines";
        marker.id = static_cast<int>(markerArray.markers.size());
        marker.frame_locked = true;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        marker.color = colors[0];
        marker.pose.orientation.w = 1;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.02;

        // Add the points to the line strip
        for (auto &point: path) {

            geometry_msgs::msg::Point vpt;
            vpt.x = point.x;
            vpt.y = point.y;
            marker.points.push_back(vpt);
        }
        markerArray.markers.push_back(marker);

        // Create markers for start and end
        if (!path.empty()) {
            visualization_msgs::msg::Marker marker{};

            marker.header.frame_id = "map";
            marker.ns = "mower_map_service_lines";
            marker.id = static_cast<int>(markerArray.markers.size());
            marker.frame_locked = true;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.type = visualization_msgs::msg::Marker::SPHERE;
            marker.color = colors[0];
            marker.pose.position.x = path.front().x;
            marker.pose.position.y = path.front().y;
            marker.scale.x = 0.1;
            marker.scale.y = marker.scale.z = 0.1;
            markerArray.markers.push_back(marker);
        }
    }


    // keep track of the color used last, so that we can use a new one for each path
    uint32_t cidx = 0;

    // Walk through the paths we send to the navigation stack
    for (auto &path: planning_result.paths) {
        // Each group gets a single line strip as marker
        visualization_msgs::msg::Marker marker;

        marker.header.frame_id = "map";
        marker.ns = "mower_map_service_lines";
        marker.id = static_cast<int>(markerArray.markers.size());
        marker.frame_locked = true;
        marker.action = visualization_msgs::msg::Marker::ADD;
        marker.type = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.color = colors[cidx];
        marker.pose.orientation.w = 1;
        marker.scale.x = marker.scale.y = marker.scale.z = 0.02;

        // Add the points to the line strip
        for (auto &point: path.path.poses) {

            geometry_msgs::msg::Point vpt;
            vpt.x = point.pose.position.x;
            vpt.y = point.pose.position.y;
            marker.points.push_back(vpt);
        }
        markerArray.markers.push_back(marker);

        // Create markers for start
        if (!path.path.poses.empty()) {
            visualization_msgs::msg::Marker marker;

            marker.header.frame_id = "map";
            marker.ns = "mower_map_service_lines";
            marker.id = static_cast<int>(markerArray.markers.size());
            marker.frame_locked = true;
            marker.action = visualization_msgs::msg::Marker::ADD;
            marker.type = visualization_msgs::msg::Marker::ARROW;
            marker.color = colors[cidx];
            marker.pose = path.path.poses.front().pose;
            marker.scale.x = 0.2;
            marker.scale.y = marker.scale.z = 0.05;
            markerArray.markers.push_back(marker);
        }

        // New color for a new path
        cidx = (cidx + 1) % colors.size();
    }
}

void traverse_from_left(std::vector<PerimeterGeneratorLoop> &contours, std::vector<Polygons> &line_groups) {
    for (auto &contour: contours) {
        if (contour.children.empty()) {
            line_groups.push_back(Polygons());
        } else {
            traverse_from_left(contour.children, line_groups);
        }
        line_groups.back().push_back(contour.polygon);
    }
}

void traverse_from_right(std::vector<PerimeterGeneratorLoop> &contours, std::vector<Polygons> &line_groups) {
    for (auto &contour: boost::adaptors::reverse(contours)) {
        if (contour.children.empty()) {
            line_groups.push_back(Polygons());
        } else {
            traverse_from_right(contour.children, line_groups);
        }
        line_groups.back().push_back(contour.polygon);
    }
}

slic3r_coverage_planner::msg::Path determinePathForOutline(std_msgs::msg::Header &header, Slic3r::Polygon &outline_poly, Slic3r::Polygons &group, bool isObstacle, Point *areaLastPoint, bool silent) {
    slic3r_coverage_planner::msg::Path path;
    path.is_outline = true;
    path.path.header = header;

    Point lastPoint;
    bool is_first_point = true;
    for (int i = 0; i < group.size(); i++) {
        auto points = group[i].equally_spaced_points(scale_(0.1));
        if (points.size() < 2) {
            if (!silent) RCLCPP_INFO(planner_logger(), "[coverage_planner] Skipping single dot");
            continue;
        }
        if (!silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] Got " << points.size() << " points");

        if (!is_first_point) {
            // Find a good transition point between the loops.
            // It should be close to the last split point, so that we don't need to traverse a lot.

            // Find the point in the current poly which is closest to the last point of the last group
            // (which is the next inner poly from this point of view).
            const auto last_x = unscale(lastPoint.x);
            const auto last_y = unscale(lastPoint.y);
            double min_distance = INFINITY;
            int closest_idx = 0;
            for (int idx = 0; idx < points.size(); ++idx) {
                const auto &pt = points[idx];
                const auto pt_x = unscale(pt.x);
                const auto pt_y = unscale(pt.y);
                double distance = sqrt((pt_x - last_x) * (pt_x - last_x) + (pt_y - last_y) * (pt_y - last_y));
                if (distance < min_distance) {
                    min_distance = distance;
                    closest_idx = idx;
                }
            }

            // In order to smooth the transition we skip some points (think spiral movement of the mower).
            // Check, that the skip did not break the path (cross the outer poly during transition).
            // If it's fine, use the smoothed path, otherwise use the shortest point to split.
            int smooth_transition_idx = (closest_idx + 3) % points.size();

            const Polygon *next_outer_poly;
            if (i < group.size() - 1) {
                next_outer_poly = &group[i + 1];
            } else {
                // we are in the outermost line, use outline for collision check
                next_outer_poly = &outline_poly;
            }
            Line connection(points[smooth_transition_idx], lastPoint);
            Point intersection_pt{};
            if (next_outer_poly->intersection(connection, &intersection_pt)) {
                // intersection, we need to transition at closest point
                smooth_transition_idx = closest_idx;
            }

            if (smooth_transition_idx > 0) {
                std::rotate(points.begin(), points.begin() + smooth_transition_idx, points.end());
            }
        }

        for (auto &pt: points) {
            if (is_first_point) {
                lastPoint = pt;
                is_first_point = false;
                continue;
            }

            // calculate pose for "lastPoint" pointing to current point

            // Direction for obstacle needs to be inversed compared to area outline, because we will reverse the point order later.
            auto dir = isObstacle ? lastPoint - pt : pt - lastPoint;

            double orientation = atan2(dir.y, dir.x);
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, orientation);

            geometry_msgs::msg::PoseStamped pose;
            pose.header = header;
            pose.pose.orientation = tf2::toMsg(q);
            pose.pose.position.x = unscale(lastPoint.x);
            pose.pose.position.y = unscale(lastPoint.y);
            pose.pose.position.z = 0;
            path.path.poses.push_back(pose);
            lastPoint = pt;
        }
    }

    if (is_first_point) {
        // there wasn't any usable point, so return the empty path
        return path;
    }

    // finally, we add the final pose for "lastPoint" with the same orientation as the last pose
    geometry_msgs::msg::PoseStamped pose;
    pose.header = header;
    pose.pose.orientation = path.path.poses.back().pose.orientation;
    pose.pose.position.x = unscale(lastPoint.x);
    pose.pose.position.y = unscale(lastPoint.y);
    pose.pose.position.z = 0;
    path.path.poses.push_back(pose);

    if (areaLastPoint != nullptr) {
        *areaLastPoint = lastPoint;
    }

    return path;
}

int relation(Polygon &subject, Polygon &clip){
    int inner_points = 0;
    int outer_points = 0;
    for(auto &pt : clip.points) {
        if(subject.contains(pt)){
            inner_points++;
        }else{
            outer_points++;
        }
    }
    if(inner_points==0){
        return -1;
    }else if(outer_points==0){
        return 1;
    }else{
        return 0;
    }
}

//polygoons are clockwise?
Polygon merge(Polygon &subject, Polygon &clip){
    Polygons subjectPolygons;
    subjectPolygons.push_back(subject);

    Polygons clipPolygons;
    clipPolygons.push_back(clip);

    Slic3r::Polygons output = Slic3r::_clipper(ClipperLib::ClipType::ctUnion,subjectPolygons,clipPolygons,false);
    if(output.size()==1){
        return output[0];
    } else {
        RCLCPP_WARN_STREAM(planner_logger(), "[coverage_planner] Unable to merge (out polygons count "<< (int)(output.size()) <<"), reverted to subject");
        return subject;
    }
}


Polygon substract(Polygon &subject, Polygon &clip){
    Polygons subjectPolygons;
    subjectPolygons.push_back(subject);

    Polygons clipPolygons;
    clipPolygons.push_back(clip);

    Slic3r::Polygons output = Slic3r::_clipper(ClipperLib::ClipType::ctDifference,subjectPolygons,clipPolygons,false);
    if(output.empty()){
        RCLCPP_WARN(planner_logger(), "[coverage_planner] Unable to substract (no output polygons), reverted to subject");
        return subject;
    }else{
        if(output.size()==1) {
            return output[0];
        } else {
            RCLCPP_WARN_STREAM(planner_logger(), "[coverage_planner] Problematic substract (output polygons count "<< (int)(output.size()) <<"), selecting buggest one ...");
            double biggestArea = 0;
            int biggestIndex = -1;
            for (int i=0; i < output.size(); i++) {
                double area = output[i].area();
                if(abs(area) > biggestArea){
                    biggestArea = abs(area);
                    biggestIndex = i;
                }
            }
            if (biggestIndex != -1)  {
                RCLCPP_WARN_STREAM(planner_logger(), "[coverage_planner] ... at index "<<biggestIndex<<". Max area "<<unscale(unscale(biggestArea))<<" m2");
                return output[biggestIndex];
            } else {
                RCLCPP_WARN_STREAM(planner_logger(), "[coverage_planner] ... reverting to subject. Max area "<<unscale(unscale(biggestArea))<<" m2");
                return subject;
            }
        }
    }
}

void printArea(std::string msg, Polygon &p) {
    double area = p.area();
    area = unscale(area);
    area = unscale(area);
    RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner]       "<<msg<< " area = " << area<<" m2");
}

bool planPath(const PlanPathSrv::Request::SharedPtr req, PlanPathSrv::Response::SharedPtr res) {
    if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] Got plan path request");
    // PORT-F: ros::Time::now() -> the node clock, which honours use_sim_time the same way.
    rclcpp::Time t1 = planner_node->get_clock()->now();

    Polygon outline_poly;
    for (auto &pt: req->outline.points) {
        outline_poly.points.push_back(Point(scale_(pt.x), scale_(pt.y)));
    }

    //double a1 = outline_poly.area();
    outline_poly.make_counter_clockwise();
    
    //double a2 = outline_poly.area();
    //ROS_INFO_STREAM("[coverage_planner] outline area before " << a1 << " after "<< a2);
    //ROS_INFO_STREAM("[coverage_planner] outline wkt " << outline_poly.wkt());

    std::vector<Polygon> holes;

    if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] total holes count "<<req->holes.size());

    //convert hols to scaled slic3r instances, remove outliers
    for (auto &hole: req->holes) {
        Polygon hole_poly;
        for (auto &pt: hole.points) {
            Point scaled_pt(scale_(pt.x), scale_(pt.y));
            hole_poly.points.push_back(scaled_pt);
        }
        if (relation(outline_poly,hole_poly)==-1) {
            if (!req->silent) RCLCPP_INFO(planner_logger(), "[coverage_planner] hole outside outline, remove");
        } else {
            if (!req->silent) RCLCPP_INFO(planner_logger(), "[coverage_planner] hole inside or intersects outline, proceed");
            hole_poly.make_clockwise();
            holes.push_back(hole_poly);
        } 
    }

    if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] total inlier holes count "<<holes.size());

    //merge intersected holes, remove holes in holes
    CHECK_INTERSECTIONS:;
    //traverse from last to first for easy remove
    for(int i = (holes.size() - 1);i>=0;i--) {
        for(int j=(i-1);j>=0;j--) {
            int rel = relation(holes[j],holes[i]);
            if(rel == 1) {
                if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] removing small hole "<< (int)i<<" from bigger hole "<<(int)j);
                #ifdef DEBUG_AREA
                    if (!req->silent) {
                        printArea("small",holes[i]);
                        printArea("bigger",holes[j]);
                    }
                #endif
                holes.erase(holes.begin()+i);
                break;
            }else if(rel==0){
                if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] merging hole "<<(int)j<<" with "<<(int)i);
                Polygon merged = merge(holes[j],holes[i]);
                #ifdef DEBUG_AREA
                    if (!req->silent) {
                        printArea("1",holes[i]);
                        printArea("2",holes[j]);
                        printArea("result",merged);
                    }
                #endif
                //order make sense
                holes.erase(holes.begin()+i);
                holes.erase(holes.begin()+j);
                holes.push_back(merged);
                goto CHECK_INTERSECTIONS;
            }
        }
    }

    if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] total clean inlier holes count "<<holes.size());

    //substract from outline intersected holes
    for(int i = (holes.size() - 1);i>=0;i--) {
        if(relation(outline_poly,holes[i])==0){
            if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] substracting from outline hole "<<(int)i);
            #ifdef DEBUG_AREA
                if (!req->silent) printArea("ouline before ",outline_poly);
            #endif
            outline_poly = substract(outline_poly,holes[i]);
            #ifdef DEBUG_AREA
                if (!req->silent) {
                    printArea("hole",holes[i]);
                    printArea("outline after",outline_poly);
                }
            #endif
            holes.erase(holes.begin()+i);
        }
    }

    if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] total true holes count "<<holes.size());

    // This ExPolygon contains our input area with holes.
    Slic3r::ExPolygon expoly(outline_poly);
    for (auto &hole: holes) {
        expoly.holes.push_back(hole);
    }

    // Results are stored here
    std::vector<Polygons> area_outlines;
    Polylines fill_lines;
    std::vector<Polygons> obstacle_outlines;


    coord_t distance = scale_(req->distance);
    coord_t outer_distance = scale_(req->outer_offset);

    // detect how many perimeters must be generated for this island
    int loops = req->perimeter_only ? 1 : req->outline_count;

    if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] generating " << loops << " outlines");

    const int loop_number = loops - 1;  // 0-indexed loops
    const int inner_loop_number = loop_number - req->outline_overlap_count;

    Polygons gaps;

    Polygons last = expoly;
    Polygons inner = last;
    if (loop_number >= 0) {  // no loops = -1

        std::vector<PerimeterGeneratorLoops> contours(loop_number + 1);    // depth => loops
        std::vector<PerimeterGeneratorLoops> holes(loop_number + 1);       // depth => loops

        for (int i = 0; i <= loop_number; ++i) {  // outer loop is 0
            Polygons offsets;

            if (i == 0) {
                offsets = offset(last,-outer_distance);
            } else {
                offsets = offset(last,-distance);
            }

            if (offsets.empty()) break;


            last = offsets;
            if (i <= inner_loop_number) {
                inner = last;
            }

            for (Polygons::const_iterator polygon = offsets.begin(); polygon != offsets.end(); ++polygon) {
                PerimeterGeneratorLoop loop(*polygon, i);
                loop.is_contour = polygon->is_counter_clockwise();
                if (loop.is_contour) {
                    contours[i].push_back(loop);
                } else {
                    holes[i].push_back(loop);
                }
            }
        }

        if (!req->silent) {
            for (int i = 0;i<contours.size();i++){
                RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] countour " << i << " has " << (int)(contours.at(i).size()) << " loops");
            }
            for (int i = 0;i<holes.size();i++){
                RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] holes " << i << " has " << (int)(holes.at(i).size()) << " loops");
            }
        }

        // nest loops: holes first
        for (int d = 0; d <= loop_number; ++d) {
            PerimeterGeneratorLoops &holes_d = holes[d];

            // loop through all holes having depth == d
            for (int i = 0; i < (int) holes_d.size(); ++i) {
                const PerimeterGeneratorLoop &loop = holes_d[i];

                // find the hole loop that contains this one, if any
                for (int t = d + 1; t <= loop_number; ++t) {
                    for (int j = 0; j < (int) holes[t].size(); ++j) {
                        PerimeterGeneratorLoop &candidate_parent = holes[t][j];
                        if (candidate_parent.polygon.contains(loop.polygon.first_point())) {
                            candidate_parent.children.push_back(loop);
                            holes_d.erase(holes_d.begin() + i);
                            --i;
                            goto NEXT_LOOP;
                        }
                    }
                }

                NEXT_LOOP:;
            }
        }

        // nest contour loops
        for (int d = loop_number; d >= 1; --d) {
            PerimeterGeneratorLoops &contours_d = contours[d];

            // loop through all contours having depth == d
            for (int i = 0; i < (int) contours_d.size(); ++i) {
                const PerimeterGeneratorLoop &loop = contours_d[i];

                // find the contour loop that contains it
                for (int t = d - 1; t >= 0; --t) {
                    for (size_t j = 0; j < contours[t].size(); ++j) {
                        PerimeterGeneratorLoop &candidate_parent = contours[t][j];
                        if (candidate_parent.polygon.contains(loop.polygon.first_point())) {
                            candidate_parent.children.push_back(loop);
                            contours_d.erase(contours_d.begin() + i);
                            --i;
                            goto NEXT_CONTOUR;
                        }
                    }
                }

                NEXT_CONTOUR:;
            }
        }

        traverse_from_right(contours[0], area_outlines);
        for (auto &hole: holes) {
            traverse_from_left(hole, obstacle_outlines);
        }

        for (auto &obstacle_group: obstacle_outlines) {
            for (auto &poly: obstacle_group) {
                std::reverse(poly.points.begin(), poly.points.end());
            }
        }
    }


    ExPolygons expp = union_ex(inner);


    
    // skip fill if perimeter only
    if(!req->perimeter_only) {
        // Go through the innermost poly and create the fill path using a Fill object
        for (auto &poly: expp) {
            Slic3r::Surface surface(Slic3r::SurfaceType::stBottom, poly);


            Slic3r::Fill *fill;
            if (req->fill_type == PlanPathSrv::Request::FILL_LINEAR) {
                fill = new Slic3r::FillRectilinear();
            } else {
                fill = new Slic3r::FillConcentric();
            }
            fill->link_max_length = scale_(1.0);
            fill->angle = req->angle;
            fill->z = scale_(1.0);
            fill->endpoints_overlap = 0;
            fill->density = 1.0;
            fill->dont_connect = false;
            fill->dont_adjust = false;
            fill->min_spacing = req->distance;
            fill->complete = false;
            fill->link_max_length = 0;

            if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] Starting Fill. Poly size:" << surface.expolygon.contour.points.size());

            Slic3r::Polylines lines = fill->fill_surface(surface);
            append_to(fill_lines, lines);
            delete fill;
            fill = nullptr;

            if (!req->silent) {
                RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] Fill Complete. Polyline count: " << lines.size());
                for (int i = 0; i < lines.size(); i++) {
                    RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] Polyline " << i << " has point count: " << lines[i].points.size());
                }
            }
        }
    }

    std_msgs::msg::Header header;
    header.stamp = planner_node->get_clock()->now();
    header.frame_id = "map";
    // PORT-C: std_msgs/msg/Header has no `seq` field in ROS 2. The ROS 1 line
    // `header.seq = 0;` is deleted, not replaced — there is nothing to set. The caller's
    // checkpoint digest is taken over the Pose bytes of the returned paths, not over the
    // header, so this does not move that digest (read from the planner README; the caller
    // itself is not ported on this branch).

    /**
     * Some postprocessing is done here. Until now we just have polygons (just points), but the ROS
     * navigation stack requires an orientation for each of those points as well.
     *
     * In order to achieve this, we split the polygon at some point to make it into a line with start and end.
     * Then we can calculate the orientation at each point by looking at the connection line between two points.
     */

    Point areaLastPoint;
    for (auto &group: area_outlines) {
        auto path = determinePathForOutline(header, outline_poly, group, false, &areaLastPoint, req->silent);
        if (!path.path.poses.empty()) {
            res->paths.push_back(path);
        }
    }

    // The order for 3d printing seems to be to sweep across the X and then up the Y axis
    // which is very inefficient for a mower. Order the holes by distance to the previous end-point instead.
    std::vector<Slic3r::Polygons> ordered_obstacle_outlines;
    if (obstacle_outlines.size() > 0) {
        // If no prev point set to the first point in first obstacle
        // Note: back() polygon is the first (outer) loop
        auto prev_point = area_outlines.size() > 0 ? &areaLastPoint :
            &obstacle_outlines.front().back().points.front();

        while (obstacle_outlines.size()) {
            // Sort be desc distance then pop closest outline from the back of the vector
            std::sort(obstacle_outlines.begin(), obstacle_outlines.end(),
                      [prev_point](Slic3r::Polygons &a, Slic3r::Polygons &b) {
                          // Note: back() polygon is the first (outer) loop
                          auto a_firstPoint = a.back().points.front();
                          double distance_a = sqrt(
                                  (a_firstPoint.x - prev_point->x) * (a_firstPoint.x - prev_point->x) +
                                  (a_firstPoint.y - prev_point->y) * (a_firstPoint.y - prev_point->y)
                          );
                          auto b_firstPoint = b.back().points.front();
                          double distance_b = sqrt(
                                  (b_firstPoint.x - prev_point->x) * (b_firstPoint.x - prev_point->x) +
                                  (b_firstPoint.y - prev_point->y) * (b_firstPoint.y - prev_point->y)
                          );
                          return distance_a >= distance_b;
                      });
            ordered_obstacle_outlines.push_back(obstacle_outlines.back());
            obstacle_outlines.pop_back();
            // Note: front() polygon is the last (inner) loop
            prev_point = &ordered_obstacle_outlines.back().front().points.back();
        }
    }

    // At this point, the obstacles outlines are still "the wrong way" (i.e. inner first, then outer ...),
    // this is intentional, because then it's easier to find good traversal points.
    // In order to make the mower approach the obstacle, we will reverse the path later.
    for (auto &group: ordered_obstacle_outlines) {
        // Reverse here to make the mower approach the obstacle instead of starting close to the obstacle
        auto path = determinePathForOutline(header, outline_poly, group, true, nullptr, req->silent);
        if (!path.path.poses.empty()) {
            std::reverse(path.path.poses.begin(), path.path.poses.end());
            res->paths.push_back(path);
        }
    }

    for (int i = 0; i < fill_lines.size(); i++) {
        auto &line = fill_lines[i];
        slic3r_coverage_planner::msg::Path path;
        path.is_outline = false;
        path.path.header = header;

        line.remove_duplicate_points();


        auto equally_spaced_points = line.equally_spaced_points(scale_(0.1));
        if (equally_spaced_points.size() < 2) {
            if (!req->silent) RCLCPP_INFO(planner_logger(), "[coverage_planner] Skipping single dot");
            continue;
        }
        if (!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] Got " << equally_spaced_points.size() << " points");

        Point *lastPoint = nullptr;
        for (auto &pt: equally_spaced_points) {
            if (lastPoint == nullptr) {
                lastPoint = &pt;
                continue;
            }

            // calculate pose for "lastPoint" pointing to current point

            auto dir = pt - *lastPoint;
            double orientation = atan2(dir.y, dir.x);
            tf2::Quaternion q;
            q.setRPY(0.0, 0.0, orientation);

            geometry_msgs::msg::PoseStamped pose;
            pose.header = header;
            pose.pose.orientation = tf2::toMsg(q);
            pose.pose.position.x = unscale(lastPoint->x);
            pose.pose.position.y = unscale(lastPoint->y);
            pose.pose.position.z = 0;
            path.path.poses.push_back(pose);
            lastPoint = &pt;
        }

        // finally, we add the final pose for "lastPoint" with the same orientation as the last pose
        geometry_msgs::msg::PoseStamped pose;
        pose.header = header;
        pose.pose.orientation = path.path.poses.back().pose.orientation;
        pose.pose.position.x = unscale(lastPoint->x);
        pose.pose.position.y = unscale(lastPoint->y);
        pose.pose.position.z = 0;
        path.path.poses.push_back(pose);

        res->paths.push_back(path);
    }

    if (visualize_plan && !req->silent) {
        visualization_msgs::msg::MarkerArray arr;
        {
            visualization_msgs::msg::Marker marker;

            marker.header.frame_id = "map";
            marker.ns = "mower_map_service_lines";
            marker.id = -1;
            marker.frame_locked = true;
            marker.action = visualization_msgs::msg::Marker::DELETEALL;
            arr.markers.push_back(marker);
        }
        createMarkers(*req, *res, arr);
        marker_array_publisher->publish(arr);
    }

    rclcpp::Time t2 = planner_node->get_clock()->now();
    if(!req->silent) RCLCPP_INFO_STREAM(planner_logger(), "[coverage_planner] plan path fishished in " << (t2-t1).seconds()<< " s");
    return true;
}


int main(int argc, char **argv) {
    // PORT-A: ros::init + ros::NodeHandle -> an rclcpp node. The service name is spelled
    // exactly as in the ROS 1 file, on the node's global namespace, so the caller's name
    // `slic3r_coverage_planner/plan_path` does not move.
    rclcpp::init(argc, argv);
    planner_node = rclcpp::Node::make_shared("slic3r_coverage_planner");

    // PORT-H: the private NodeHandle's param() -> a declared parameter. Same name, same
    // default (true), same single parameter.
    planner_node->declare_parameter("visualize_plan", true);
    planner_node->get_parameter("visualize_plan", visualize_plan);

    if (visualize_plan) {
        // PORT-E: ROS 1's latched advertise(…, 100, true) is a transient_local QoS profile
        // here — a late subscriber still receives the last published marker array.
        marker_array_publisher = planner_node->create_publisher<visualization_msgs::msg::MarkerArray>(
                "slic3r_coverage_planner/path_marker_array",
                rclcpp::QoS(100).transient_local());
    }

    rclcpp::Service<PlanPathSrv>::SharedPtr plan_path_srv =
            planner_node->create_service<PlanPathSrv>("slic3r_coverage_planner/plan_path", planPath);

    // PORT-A: ros::spin() -> rclcpp::spin: one thread, one callback at a time, so the
    // caller still blocks for the whole plan and a second caller waits.
    rclcpp::spin(planner_node);
    rclcpp::shutdown();
    return 0;
}
