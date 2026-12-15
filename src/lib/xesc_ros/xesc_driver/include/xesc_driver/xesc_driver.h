//
// Created by clemens on 03.07.22.
//

#ifndef SRC_XESC_DRIVER_H
#define SRC_XESC_DRIVER_H

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include <xesc_interface/xesc_interface.h>

#include "vesc_driver/vesc_driver.h"

namespace xesc_driver  {
    /**
     * The family's one driver entry point: reads `xesc_type` and owns whichever concrete
     * ESC driver that names, behind the `xesc_interface` base.
     *
     * This build supports `xesc_mini` (the VESC driver) only. `xesc_2040` and `xesc_yfr4`
     * named drivers that were catkin packages excluded from the build and were deleted from
     * the tree on 2026-12-15 by owner ruling (board task-136, VESC being the shipping
     * hardware), so naming them is a configuration error this class answers with a named
     * refusal rather than a linker error or a crash:
     * h2-brief §3.2 rules the response (log the offending value, hold no driver, and leave
     * the exit decision to the caller — no shutdown call from inside a library).
     */
    class XescDriver: public xesc_interface::XescInterface {
    public:
        /**
         * The refusal text, spelled once and pinned by a test. A caller that greps for it —
         * or a bench script that decides what to do — needs a string that does not drift.
         * `%s` is the offending value, quoted so an empty or whitespace type is visible.
         */
        static constexpr const char *kUnportedTypeMessage =
                "xesc_type '%s' is not ported; this build supports xesc_mini only";

        explicit XescDriver(rclcpp::Node::SharedPtr node);

        ~XescDriver() override;

        void getStatus(xesc_msgs::msg::XescStateStamped &state) override;

        void getStatusBlocking(xesc_msgs::msg::XescStateStamped &state) override;

        void setDutyCycle(float duty_cycle) override;

        void stop() override;

        /**
         * False when the constructor refused — which is how the bench node knows to exit
         * nonzero instead of idling with a null driver.
         */
        bool valid() const { return xesc_driver != nullptr; }

    private:
        // Owned through the base pointer, and deleted through it. That is exactly why
        // `XescInterface` needed a virtual destructor first (N3, H2 commit 1): the derived
        // destructor is what stops the driver's threads.
        xesc_interface::XescInterface *xesc_driver = nullptr;
        rclcpp::Node::SharedPtr node_;
    };
}

#endif //SRC_XESC_DRIVER_H
