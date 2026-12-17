/*************************************************************************
 *                                                                       *
 * Open Dynamics Engine, Copyright (C) 2001,2002 Russell L. Smith.       *
 * All rights reserved.  Email: russ@q12.org   Web: www.q12.org          *
 *                                                                       *
 * This library is free software; you can redistribute it and/or         *
 * modify it under the terms of EITHER:                                  *
 *   (1) The GNU Lesser General Public License as published by the Free  *
 *       Software Foundation; either version 2.1 of the License, or (at  *
 *       your option) any later version. The text of the GNU Lesser      *
 *       General Public License is included with this library in the     *
 *       file LICENSE.TXT.                                               *
 *   (2) The BSD-style license that is included with this library in     *
 *       the file LICENSE-BSD.TXT.                                       *
 *                                                                       *
 * This library is distributed in the hope that it will be useful,       *
 * but WITHOUT ANY WARRANTY; without even the implied warranty of        *
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the files    *
 * LICENSE.TXT and LICENSE-BSD.TXT for more details.                     *
 *                                                                       *
 *************************************************************************/

#ifndef _ODE_CONTACT_H_
#define _ODE_CONTACT_H_

#include <ode/common.h>

#ifdef __cplusplus
extern "C" {
#endif


enum {
  dContactMu2	  = 0x001,      /**< Use axis dependent friction */
  dContactAxisDep = 0x001,      /**< Same as above */
  dContactFDir1	  = 0x002,      /**< Use FDir for the first friction value */
  dContactBounce  = 0x004,      /**< Restore collision energy anti-parallel to the normal */
  dContactSoftERP = 0x008,      /**< Don't use global erp for penetration reduction */
  dContactSoftCFM = 0x010,      /**< Don't use global cfm for penetration constraint */
  dContactMotion1 = 0x020,      /**< Use a non-zero target velocity for the constraint */
  dContactMotion2 = 0x040, 
  dContactMotionN = 0x080, 
  dContactSlip1	  = 0x100,      /**< Force-dependent slip. */
  dContactSlip2	  = 0x200, 
  dContactRolling = 0x400,      /**< Rolling/Angular friction */
  dContactInelastic = 0x800,    /**< Allow inward contact force for inelastic collision */

  dContactApprox0   = 0x0000,
  dContactApprox1_1 = 0x1000,
  dContactApprox1_2 = 0x2000,
  dContactApprox1_N = 0x4000,   /**< For rolling friction */
  dContactApprox1   = 0x7000
};


/**
 * @brief Surface properties of a contact, used by the contact joint.
 *
 * @a mode and @a mu are always used. Each other field is used only when the
 * flag named in its description is set in @a mode.
 *
 * Friction and rolling friction limits are fixed force (or torque) limits by
 * default. The dContactApprox1 flags make them coefficients instead, which
 * are multiplied by the normal force (friction pyramid approximation).
 *
 * @ingroup joints
 */
typedef struct dSurfaceParameters {
  /* must always be defined */
  int   mode;                   /**< Bitwise OR of dContactMu2, dContactBounce and the other dContact flags */
  dReal mu;                     /**< Coulomb friction in friction direction 1, and in direction 2 unless dContactMu2 is set: 0 for none, dInfinity to never slip */

  /* only defined if the corresponding flag is set in mode */
  dReal mu2;                    /**< Coulomb friction in friction direction 2 (dContactMu2) */
  dReal rho;                    /**< Rolling friction around friction direction 1, and around all three axes unless dContactAxisDep is set (dContactRolling) */
  dReal rho2;                   /**< Rolling friction around friction direction 2 (dContactRolling and dContactAxisDep) */
  dReal rhoN;                   /**< Spinning friction, around the contact normal (dContactRolling and dContactAxisDep) */
  dReal bounce;                 /**< Coefficient of restitution, from 0 (no bounce) to 1 (dContactBounce) */
  dReal bounce_vel;             /**< Bouncing threshold: minimum incoming velocity for a bounce (dContactBounce) */
  dReal soft_erp;               /**< Error reduction parameter of the contact normal, used instead of the world's (dContactSoftERP) */
  dReal soft_cfm;               /**< Constraint force mixing of the contact normal, used instead of the world's (dContactSoftCFM) */
  dReal motion1;                /**< Surface velocity in friction direction 1, like a conveyor belt (dContactMotion1) */
  dReal motion2;                /**< Surface velocity in friction direction 2 (dContactMotion2) */
  dReal motionN;                /**< Surface velocity along the contact normal (dContactMotionN) */
  dReal slip1;                  /**< Force-dependent slip in friction direction 1: the surfaces slide at a speed proportional to the tangential force (dContactSlip1) */
  dReal slip2;                  /**< Force-dependent slip in friction direction 2 (dContactSlip2) */
  dReal inward_force_limit;     /**< Inward force limit, zero or a negative number up to -dInfinity (dContactInelastic) */
} dSurfaceParameters;


/**
 * @brief Describe the contact point between two geoms.
 *
 * If two bodies touch, or if a body touches a static feature in its 
 * environment, the contact is represented by one or more "contact 
 * points", described by dContactGeom.
 *
 * The convention is that if body 1 is moved along the normal vector by 
 * a distance depth (or equivalently if body 2 is moved the same distance 
 * in the opposite direction) then the contact depth will be reduced to 
 * zero. This means that the normal vector points "in" to body 1.
 *
 * @ingroup collide
 */
typedef struct dContactGeom {
    dVector3 pos;          /**< contact position*/
    dVector3 normal;       /**< normal vector*/
    dReal depth;           /**< penetration depth*/
    dGeomID g1;            /**< the first colliding geom*/
    dGeomID g2;            /**< the second colliding geom*/
    int side1;             /**< index of the triangle of @a g1 in contact if @a g1 is a triangle mesh, -1 otherwise*/
    int side2;             /**< index of the triangle of @a g2 in contact if @a g2 is a triangle mesh, -1 otherwise*/
} dContactGeom;


/**
 * @brief Contact information used by the contact joint.
 *
 * Pass it to dJointCreateContact().
 *
 * @ingroup joints
 */
typedef struct dContact {
  dSurfaceParameters surface;   /**< surface properties, set by the user */
  dContactGeom geom;            /**< contact point, as filled in by dCollide() */
  dVector3 fdir1;               /**< friction direction 1 if dContactFDir1 is set in surface.mode, computed otherwise: a unit vector perpendicular to the contact normal. Direction 2 is perpendicular to both. */
} dContact;


#ifdef __cplusplus
}
#endif

#endif
