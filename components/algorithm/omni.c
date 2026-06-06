/****************************************************************************
 *  Copyright (C) 2020 RoboMaster.
 *
 *  This program is free software: you can redistribute it and/or modify
 *  it under the terms of the GNU General Public License as published by
 *  the Free Software Foundation, either version 3 of the License, or
 *  (at your option) any later version.
 *
 *  This program is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 *  GNU General Public License for more details.
 *
 *  You should have received a copy of the GNU General Public License
 *  along with this program. If not, see <http://www.gnu.org/licenses/>.
 ***************************************************************************/

#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#include "omni.h"

#ifndef RADIAN_COEF
    #define RADIAN_COEF 57.295779513f
#endif

#define OMNI_SQRT2 1.41421356f
#define OMNI_EPSILON 1e-6f

#define OMNI_VAL_LIMIT(val, min, max) \
  do                                  \
  {                                   \
    if ((val) <= (min))               \
    {                                 \
      (val) = (min);                  \
    }                                 \
    else if ((val) >= (max))          \
    {                                 \
      (val) = (max);                  \
    }                                 \
  } while (0)

/**
  * @brief omni glb_chassis velocity decomposition.F:forword; B:backword; L:left; R:right
  * @param input : ccx=+vx(mm/s)  ccy=+vy(mm/s)  ccw=+vw(deg/s)
  *        output: every wheel speed(rpm)
  * @note  1=FR 2=FL 3=BL 4=BR
  */
void omni_calculate(struct omni *omni)
{
    static float rotate_ratio_fr;
    static float rotate_ratio_fl;
    static float rotate_ratio_bl;
    static float rotate_ratio_br;
    static float wheel_rpm_ratio;
    float half_sum;

    if (omni == NULL)
    {
        return;
    }

    if (omni->param.wheel_perimeter <= OMNI_EPSILON)
    {
        memset(omni->wheel_rpm, 0, sizeof(omni->wheel_rpm));
        return;
    }

    half_sum = (omni->param.wheelbase + omni->param.wheeltrack) / 2.0f;

    rotate_ratio_fr = (half_sum - omni->param.rotate_x_offset + omni->param.rotate_y_offset) / RADIAN_COEF;
    rotate_ratio_fl = (half_sum - omni->param.rotate_x_offset - omni->param.rotate_y_offset) / RADIAN_COEF;
    rotate_ratio_bl = (half_sum + omni->param.rotate_x_offset - omni->param.rotate_y_offset) / RADIAN_COEF;
    rotate_ratio_br = (half_sum + omni->param.rotate_x_offset + omni->param.rotate_y_offset) / RADIAN_COEF;

    wheel_rpm_ratio = 60.0f / (omni->param.wheel_perimeter * MOTOR_DECELE_RATIO * OMNI_SQRT2);

    OMNI_VAL_LIMIT(omni->speed.vx, -MAX_CHASSIS_VX_SPEED, MAX_CHASSIS_VX_SPEED); //mm/s
    OMNI_VAL_LIMIT(omni->speed.vy, -MAX_CHASSIS_VY_SPEED, MAX_CHASSIS_VY_SPEED); //mm/s
    OMNI_VAL_LIMIT(omni->speed.vw, -MAX_CHASSIS_VW_SPEED, MAX_CHASSIS_VW_SPEED); //deg/s

    float wheel_rpm[4];
    float max_rpm = 0.0f;

    wheel_rpm[0] = (-omni->speed.vx - omni->speed.vy - omni->speed.vw * rotate_ratio_fr) * wheel_rpm_ratio;
    wheel_rpm[1] = (-omni->speed.vx + omni->speed.vy + omni->speed.vw * rotate_ratio_fl) * wheel_rpm_ratio;
    wheel_rpm[2] = (omni->speed.vx + omni->speed.vy - omni->speed.vw * rotate_ratio_bl) * wheel_rpm_ratio;
    wheel_rpm[3] = (omni->speed.vx - omni->speed.vy + omni->speed.vw * rotate_ratio_br) * wheel_rpm_ratio;

    //find max item
    for (uint8_t i = 0; i < 4; i++)
    {
        if (fabsf(wheel_rpm[i]) > max_rpm)
        {
            max_rpm = fabsf(wheel_rpm[i]);
        }
    }

    //equal proportion
    if (max_rpm > MAX_WHEEL_RPM)
    {
        float rate = MAX_WHEEL_RPM / max_rpm;

        for (int i = 0; i < 4; i++)
        {
            wheel_rpm[i] *= rate;
        }
    }

    memcpy(omni->wheel_rpm, wheel_rpm, sizeof(wheel_rpm));
}

/**
  * @brief get omni chassis odometry, using global yaw gyro angle.
  * @param
  * @note
  */
void omni_position_measure(struct omni *omni, struct omni_motor_fdb wheel_fdb[])
{
    static float rotate_ratio;
    static float rpm_ratio;
    static float ecd_ratio;
    static double omni_angle;
    static double last_d_x, last_d_y, last_d_w, d_x, d_y, d_w, diff_d_x, diff_d_y, diff_d_w;
    static double position_x, position_y, angle_w;
    static double v_x, v_y, v_w;

    if ((omni == NULL) || (wheel_fdb == NULL))
    {
        return;
    }

    if (omni->param.wheel_perimeter <= OMNI_EPSILON)
    {
        memset(&omni->position, 0, sizeof(omni->position));
        return;
    }

    rotate_ratio = (omni->param.wheelbase + omni->param.wheeltrack) / 2.0f;
    ecd_ratio = omni->param.wheel_perimeter * MOTOR_DECELE_RATIO / (2.0f * OMNI_SQRT2 * MOTOR_ENCODER_ACCURACY);
    rpm_ratio = omni->param.wheel_perimeter * MOTOR_DECELE_RATIO / (2.0f * OMNI_SQRT2 * 60.0f);

    last_d_x = d_x;
    last_d_y = d_y;
    last_d_w = d_w;
    d_x = ecd_ratio * (-wheel_fdb[0].total_ecd - wheel_fdb[1].total_ecd + wheel_fdb[2].total_ecd + wheel_fdb[3].total_ecd);
    d_w = ecd_ratio * (-wheel_fdb[0].total_ecd + wheel_fdb[1].total_ecd - wheel_fdb[2].total_ecd + wheel_fdb[3].total_ecd) / rotate_ratio;
    d_y = ecd_ratio * (-wheel_fdb[0].total_ecd + wheel_fdb[1].total_ecd + wheel_fdb[2].total_ecd - wheel_fdb[3].total_ecd)
          + omni->param.rotate_x_offset * d_w;

    diff_d_x = d_x - last_d_x;
    diff_d_y = d_y - last_d_y;
    diff_d_w = d_w - last_d_w;

    /* use glb_chassis gyro angle data */
    omni_angle = omni->gyro.yaw_gyro_angle / RADIAN_COEF;

    position_x += diff_d_x * cosf(omni_angle) - diff_d_y * sinf(omni_angle);
    position_y += diff_d_x * sinf(omni_angle) + diff_d_y * cosf(omni_angle);
    angle_w += diff_d_w;

    omni->position.position_x_mm = position_x;        //mm
    omni->position.position_y_mm = position_y;        //mm
    omni->position.angle_deg = angle_w * RADIAN_COEF; //degree

    v_x = rpm_ratio * (-wheel_fdb[0].speed_rpm - wheel_fdb[1].speed_rpm + wheel_fdb[2].speed_rpm + wheel_fdb[3].speed_rpm);
    v_w = rpm_ratio * (-wheel_fdb[0].speed_rpm + wheel_fdb[1].speed_rpm - wheel_fdb[2].speed_rpm + wheel_fdb[3].speed_rpm) / rotate_ratio;
    v_y = rpm_ratio * (-wheel_fdb[0].speed_rpm + wheel_fdb[1].speed_rpm + wheel_fdb[2].speed_rpm - wheel_fdb[3].speed_rpm)
          + omni->param.rotate_x_offset * v_w;

    omni->position.v_x_mm = v_x;                 //mm/s
    omni->position.v_y_mm = v_y;                 //mm/s
    omni->position.rate_deg = v_w * RADIAN_COEF; //degree/s
}
