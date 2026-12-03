// Does the exported plugin description actually load?
//
// This is the gate for the whole re-parenting: the XML export, the library name in <library path=...>,
// the C++ type and the base_class_type have to agree, and pluginlib is the only thing in the stack that
// reads all four together. A wrong <library path> or a missing PLUGINLIB_EXPORT_CLASS configures green
// and fails at run time, which is the failure direction this test exists to close.

#include <gtest/gtest.h>

#include <memory>
#include <string>

#include "pluginlib/class_loader.hpp"

#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"

TEST(PluginLoad, ControllerResolvesThroughPluginlib)
{
    pluginlib::ClassLoader<nav2_core::Controller> loader("nav2_core", "nav2_core::Controller");
    ASSERT_TRUE(loader.isClassAvailable("ftc_local_planner/FTCPlanner"))
        << "the nav2_core plugin export did not surface ftc_local_planner/FTCPlanner";
    auto controller = loader.createSharedInstance("ftc_local_planner/FTCPlanner");
    ASSERT_NE(controller, nullptr);
    // pluginlib reports the short name from the XML `name` attribute; the lookup key is the
    // qualified one, and isClassAvailable above is what proves the qualified id resolves.
    EXPECT_EQ(loader.getName("ftc_local_planner/FTCPlanner"), "FTCPlanner");
    EXPECT_EQ(loader.getClassType("ftc_local_planner/FTCPlanner"), "ftc_local_planner::FTCPlanner");
}

TEST(PluginLoad, GoalCheckerResolvesThroughPluginlib)
{
    pluginlib::ClassLoader<nav2_core::GoalChecker> loader("nav2_core", "nav2_core::GoalChecker");
    ASSERT_TRUE(loader.isClassAvailable("ftc_local_planner/FTCGoalChecker"))
        << "the FTC goal checker is a separate component and must be separately loadable";
    auto checker = loader.createSharedInstance("ftc_local_planner/FTCGoalChecker");
    ASSERT_NE(checker, nullptr);
    EXPECT_EQ(loader.getClassType("ftc_local_planner/FTCGoalChecker"), "ftc_local_planner::FTCGoalChecker");
}

TEST(PluginLoad, BothClassesComeFromOneLibrary)
{
    // The goal checker reads the controller's completion state through a process-local registry. That
    // only holds while both classes live in one dlopened library; this pins the invariant the CMakeLists
    // comment claims.
    pluginlib::ClassLoader<nav2_core::Controller> controller_loader("nav2_core", "nav2_core::Controller");
    pluginlib::ClassLoader<nav2_core::GoalChecker> checker_loader("nav2_core", "nav2_core::GoalChecker");
    const std::string controller_lib = controller_loader.getClassLibraryPath("ftc_local_planner/FTCPlanner");
    const std::string checker_lib = checker_loader.getClassLibraryPath("ftc_local_planner/FTCGoalChecker");
    EXPECT_FALSE(controller_lib.empty());
    EXPECT_EQ(controller_lib, checker_lib)
        << "splitting the plugins into two libraries gives each its own registry copy";
}

int main(int argc, char ** argv)
{
    testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
