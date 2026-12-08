/*********************************************************************
 * Copyright (c) 2019, SoftBank Corp.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of Softbank Corp. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 ********************************************************************/

/** NOTE *************************************************************
 * This program had been developed by Michael T. Boulet at MIT under
 * the BSD 3-clause License until Dec. 2016. Since Nov. 2019, Softbank
 * Corp. takes over development as new packages.
 ********************************************************************/

#ifndef VESC_DRIVER_VESC_INTERFACE_H_
#define VESC_DRIVER_VESC_INTERFACE_H_

#include <exception>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <chrono>
#include <condition_variable>

#include <pthread.h>
#include <mutex>
// The serial seam, not the serial library (h2-brief §3.4: after this step no driver package
// names `serial::Serial`; `hwcomm_proxy` is the only place that does). Site 1 of the design's
// seven-site table is this header's former `serial::Serial serial_` member at `:157`.
#include <hwcomm_proxy/i_serial_port.h>
#include <boost/crc.hpp>
#include <boost/noncopyable.hpp>

#include "vesc_driver/vesc_packet.h"
#include "vesc_driver/vesc_packet_factory.h"

namespace vesc_driver {
    enum VESC_CONNECTION_STATE {
        DISCONNECTED = 0,
        WAITING_FOR_FW = 1,
        CONNECTED_INCOMPATIBLE_FW = 2,
        CONNECTED = 3,
    };

    struct VescStatusStruct {
        uint32_t seq;
        uint8_t fw_version_major;
        uint8_t fw_version_minor;
        VESC_CONNECTION_STATE connection_state;
        double voltage_input;        // input voltage (volt)
        double temperature_pcb;      // temperature of printed circuit board (degrees Celsius)
        double temperature_motor;      // temperature of printed circuit board (degrees Celsius)
        double current_motor;        // motor current (ampere)
        double current_input;        // input current (ampere)
        double speed_erpm;                // motor velocity (rad/s)
        double duty_cycle;           // duty cycle (0 to 1)
        double charge_drawn;         // electric charge drawn from input (ampere-hour)
        double charge_regen;         // electric charge regenerated to input (ampere-hour)
        double energy_drawn;         // energy drawn from input (watt-hour)
        double energy_regen;         // energy regenerated to input (watt-hour)
        double displacement;         // net tachometer (counts)
        double distance_traveled;    // total tachnometer (counts)
        uint32_t tacho;
        uint32_t tacho_absolute;
        bool direction;
        uint8_t fault_code;
    };

/**
 * Class providing an interface to the Vedder VESC motor controller via a serial port interface.
 */
    class VescInterface : private boost::noncopyable {
    public:
        typedef std::function<void(const std::string &)> ErrorHandlerFunction;

        /**
         * Creates a VescInterface object. Opens the serial port interface to the VESC if @p port is not
         * empty, otherwise the serial port remains closed until connect() is called.
         *
         * @param port Address of the serial port, e.g. '/dev/ttyUSB0'.
         *
         * @param serial_port The byte source, injected. Constructor-time composition, per the
         * design §1: the driver never decides what is behind the seam — a real device
         * (`ProxySerial`) and a `uartlog/v1` fixture (`ReplayPort`) are both just an
         * `ISerialPort`. The old default construction of a `serial::Serial` member here, with
         * 115200 + `simpleTimeout(100)` + 8N1, moved verbatim into `ProxySerial`'s default
         * constructor so those semantics survive the seam (h2-brief §3.4).
         */
        VescInterface(const ErrorHandlerFunction &error_handler, hwcomm_proxy::ISerialPort &serial_port,
                      uint32_t state_request_millis = 20);

        /**
         * VescInterface destructor.
         */
        ~VescInterface();

        void setDutyCycle(double duty_cycle);

        void setCurrent(double current);

        void setBrake(double brake);

        void setSpeed(double speed);

        void setPosition(double position);

        void start(const std::string &port);

        void stop();

        void get_status(VescStatusStruct *status);
        void wait_for_status(VescStatusStruct *status);
        void requestFWVersion();
        void requestState();

    private:
        /**
         * Send a VESC packet.
         */
        bool send(const VescPacket &packet);

        static void *rx_thread_helper(void *context) {
            return ((VescInterface *) context)->rx_thread();
        }
        static void *update_thread_helper(void *context) {
            return ((VescInterface *) context)->update_thread();
        }


        void *rx_thread();
        void *update_thread();

        void handle_packet(VescPacketConstPtr packet);

        pthread_t rx_thread_handle_;
        pthread_t update_thread_handle_;
        bool rx_thread_run_ = false;
        bool update_thread_run_ = false;
        // Guards the two pthread_join() calls in stop(). Without it, an object destroyed
        // without ever having been started — which the constructor's "serial_port parameter
        // required" throw does, and did upstream too — joins uninitialised thread handles,
        // which is undefined behaviour, not a no-op. `stop()` runs from ~VescInterface, so the
        // throw path reaches it.
        bool threads_started_ = false;


        ErrorHandlerFunction error_handler_;
        // Was `serial::Serial serial_` (design §4, site 1). A reference, not a value: the
        // injector owns the port and must keep it alive for at least as long as this object —
        // which is why `VescDriver` declares its own port member BEFORE `vesc_`, so destruction
        // order matches construction order.
        hwcomm_proxy::ISerialPort &serial_port_;
        std::string port_;
        std::mutex status_mutex_;
        // since multiple threads will call the send() function, we need a mutex.
        std::mutex serial_tx_mutex_;
        std::condition_variable status_cv_;
        // Zero-initialised, and that is not cosmetic: `rx_thread()` assigns `status_ = {0}` only
        // once it is running (:90 and :98), while `get_status()` can be called the instant after
        // the constructor returns. The scenario tests measured the difference — a first poll
        // that beat the thread read uninitialised memory and reported a `seq` big enough to
        // satisfy the wait and `double` fields whose bits were pointer values (~7e-310).
        struct VescStatusStruct status_{};

        uint32_t state_request_millis;
        // Both were uninitialised at the base (declared with no initialiser at :170-171) and
        // both are READ before anything writes them: `last_request` by the 250 ms FW-retry gate
        // in update_thread() and `last_response` by the 1000 ms watchdog in rx_thread(). Reading
        // them is undefined behaviour, so the first pass through either gate depended on
        // whatever happened to be on the stack.
        //
        // They start at *construction time*, not at the clock epoch, and that distinction is
        // load-bearing rather than cosmetic — measured, not reasoned: with an epoch start the
        // watchdog's first pass sees an infinite gap, and that branch does `buffer.clear()`
        // (`vesc_interface.cpp:194`), which deletes bytes that were read on the very same
        // pass. A fixture with a single frame then never reaches the scanner at all, and the
        // driver reports nothing but watchdog timeouts. From construction time the gate means
        // what the code says: 250 ms without a firmware answer, 1000 ms without any response.
        std::chrono::time_point<std::chrono::steady_clock> last_request{std::chrono::steady_clock::now()};
        std::chrono::time_point<std::chrono::steady_clock> last_response{std::chrono::steady_clock::now()};
    };

}  // namespace xesc_2040_driver

#endif  // VESC_DRIVER_VESC_INTERFACE_H_
