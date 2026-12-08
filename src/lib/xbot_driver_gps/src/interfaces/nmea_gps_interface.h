//
// Created by clemens on 10.01.23.
//

#ifndef OPEN_MOWER_ROS_NMEA_GPS_INTERFACE_H
#define OPEN_MOWER_ROS_NMEA_GPS_INTERFACE_H
#include "gps_interface.h"
#include <nmeaparse/nmea.h>

#include <nmeaparse/NMEAParser.h>
#include <nmeaparse/NumberConversion.h>

using namespace nmea;

namespace xbot {
    namespace driver {
        namespace gps {
            class NmeaGpsInterface : public GpsInterface {
            public:
                NmeaGpsInterface(bool verboseLogging, bool reportEveryUpdate);
            protected:
                void reset_parser_state() override;

                size_t parse_rx_buffer() override;

            private:
                NMEAParser parser;
                GPSService gps;

                // The "skip a repeating GSA" witness (the comparison at nmea_gps_interface.cpp:51).
                // It used to be a LOCAL of the constructor, captured by reference into the
                // onUpdate lambda — a lambda that runs later, on the rx thread, after the
                // constructor returned. Reading it was UB and WRITING it (line 54) scribbled over
                // whatever the main thread's stack had reused, which is the shape of a random
                // crash rather than a clean failure. Measured with AddressSanitizer,
                // acceptance/H4/raw/10: `stack-use-after-return … nmea_gps_interface.cpp:51 …
                // 'last_GSA_ms' (line 34)`, with the faulting frame being the constructor. The
                // defect is upstream, not H4's: the same four lines are byte-identical at the
                // base 8f7c1bb41730 (git show, checked before touching it). A member is the
                // smallest faithful repair: same witness, same comparisons, now with the lifetime
                // the lambda always assumed.
                uint64_t last_GSA_ms_ = 0;
            };
        }
    }
}


#endif //OPEN_MOWER_ROS_NMEA_GPS_INTERFACE_H
