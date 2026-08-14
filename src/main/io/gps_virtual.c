/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include <stdbool.h>
#include <stdint.h>

#include "platform.h"

#if ENABLE_SIMULATOR_MULTITHREAD
#include <pthread.h>
#endif

#ifdef USE_VIRTUAL_GPS

#include "io/gps_virtual.h"

static gpsSolutionData_t gpsVirtualData;
static uint32_t updateCount = 0;

#if ENABLE_SIMULATOR_MULTITHREAD
static pthread_mutex_t gpsVirtualDataLock = PTHREAD_MUTEX_INITIALIZER;
#define GPS_VIRTUAL_DATA_LOCK() pthread_mutex_lock(&gpsVirtualDataLock)
#define GPS_VIRTUAL_DATA_UNLOCK() pthread_mutex_unlock(&gpsVirtualDataLock)
#else
#define GPS_VIRTUAL_DATA_LOCK()
#define GPS_VIRTUAL_DATA_UNLOCK()
#endif

static int16_t constrainVelocityCmS(double velocityMps)
{
    const double velocityCmS = velocityMps * 100.0;
    if (velocityCmS > INT16_MAX) {
        return INT16_MAX;
    }
    if (velocityCmS < INT16_MIN) {
        return INT16_MIN;
    }
    return (int16_t)velocityCmS;
}

static uint16_t constrainSpeedCmS(double speedMps)
{
    const double speedCmS = speedMps * 100.0;
    if (speedCmS <= 0.0) {
        return 0;
    }
    if (speedCmS > UINT16_MAX) {
        return UINT16_MAX;
    }
    return (uint16_t)speedCmS;
}

void setVirtualGPS(double latitude, double longitude, double altiutude, double speed, double speed3D, double course, double velNorth, double velEast, double velDown)
{
    GPS_VIRTUAL_DATA_LOCK();

    // The feeder and GPS task can run concurrently, so publish each solution
    // as one locked frame instead of allowing a field-by-field torn read.
    gpsVirtualData.numSat = 12;    // satellites_in_view
    gpsVirtualData.acc.hAcc = 500; // horizontal_pos_accuracy - convert cm to mm
    gpsVirtualData.acc.vAcc = 500; // vertical_pos_accuracy - convert cm to mm
    gpsVirtualData.acc.sAcc = 400; // horizontal_vel_accuracy - convert cm to mm
    gpsVirtualData.dop.pdop = 100; // DOP fields are stored as value * 100.
    gpsVirtualData.dop.hdop = 100;
    gpsVirtualData.dop.vdop = 100;
    gpsVirtualData.llh.lon = (int32_t)(longitude * GPS_DEGREES_DIVIDER);
    gpsVirtualData.llh.lat = (int32_t)(latitude * GPS_DEGREES_DIVIDER);
    gpsVirtualData.llh.altCm = (int32_t)(altiutude * 100.0); // alt, cm
    gpsVirtualData.groundSpeed = constrainSpeedCmS(speed);  // cm/sec
    gpsVirtualData.speed3d = constrainSpeedCmS(speed3D);    // cm/sec
    gpsVirtualData.groundCourse = (uint16_t)(course * 10.0); // decidegrees
    // The position estimator fuses NED velocity as a measurement; left
    // zeroed it drags the velocity estimate toward zero during flight.
    gpsVirtualData.velned.velN = constrainVelocityCmS(velNorth); // cm/sec
    gpsVirtualData.velned.velE = constrainVelocityCmS(velEast);  // cm/sec
    gpsVirtualData.velned.velD = constrainVelocityCmS(velDown);  // cm/sec

    const uint32_t next = __atomic_load_n(&updateCount, __ATOMIC_RELAXED) + 1;
    __atomic_store_n(&updateCount, next, __ATOMIC_RELEASE);
    GPS_VIRTUAL_DATA_UNLOCK();
}

void getVirtualGPS(gpsSolutionData_t *gpsSolData)
{
    GPS_VIRTUAL_DATA_LOCK();
    *gpsSolData = gpsVirtualData;
    GPS_VIRTUAL_DATA_UNLOCK();
}

uint32_t getVirtualGPSUpdateCount(void)
{
    return __atomic_load_n(&updateCount, __ATOMIC_ACQUIRE);
}
#endif
