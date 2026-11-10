/*
 * This program source code file is part of KiCad, a free EDA CAD application.
 *
 * Copyright The KiCad Developers, see AUTHORS.txt for contributors.
 *
 * This program is free software; you can redistribute it and/or
 * modify it under the terms of the GNU General Public License
 * as published by the Free Software Foundation; either version 2
 * of the License, or (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifndef __PNS_BRAID_FAN_PARAMS_H
#define __PNS_BRAID_FAN_PARAMS_H

#include <algorithm>
#include <cmath>

namespace PNS {

/**
 * The shape of a braid bundle's fans (BRAID_FAN): every number the fans are drawn with, each
 * with its default.  Part of BRAID_BUNDLE::PARAMS (m_fan).
 */
struct BRAID_FAN_PARAMS
{
    enum class STYLE
    {
        CURVED,      ///< Each net sweeps from its lane into its pad on a smooth curve.
        STAIRCASE    ///< Each net turns once at 45 degrees, the turns staggered (milestone 8).
    };

    STYLE m_style = STYLE::CURVED;

    /**
     * The tightest bend of a curved fan track's centreline (IU).  Negative (the default) is the
     * body's own: its innermost lane at a corner turns on a radius of one track pitch (the track
     * width plus the clearance), and so may a fan track.
     */
    int m_minRadius = -1;

    /// The steepest a curved fan track runs across the bundle's direction (radians).
    double m_maxAngle = M_PI / 3.0;

    /**
     * Curves are drawn as straight chords: the body's corners, its ramps (where the lanes spread
     * and close), its stage motion and its detours as well as the fans.  Each chord strays at
     * most this far from the true curve (IU: 3 micrometres by default), so a curve is as smooth
     * at a large radius as at a small one...
     */
    int m_chordError = 3000;

    /// ...with no chord on a round curve shorter than this (IU: 25 micrometres), so a tight
    /// bend does not take hundreds of vertices...
    int m_minChord = 25000;

    /// ...nor any chord turning more than this (radians).
    double m_arcStep = M_PI / 18.0;

    /**
     * The copper carries arcs (KiCad's arc tracks) where the curves are: the body's corners
     * as arcs concentric with the spine's (exact), its ramps and stage motion, the fans and the
     * peels as arcs fitted within m_chordError of their curves, tangent where they meet.  The
     * bundle is still worked out on its chords; the placer's probes are twice the chord error
     * wider each side for the arcs' bow past them and a fit's stray.  Off: the chords are the copper, as before arcs.
     */
    bool m_arcs = true;

    /**
     * How far each chord along a circle of radius aRadius turns: as far as the chord error
     * allows, not less than the shortest chord needs, never more than m_arcStep.
     */
    double ChordAngle( double aRadius ) const
    {
        if( !( aRadius > 0.0 ) )
            return m_arcStep;

        const double error = std::max( 1.0, (double) m_chordError );
        const double byError = error >= aRadius ? M_PI : 2.0 * std::acos( 1.0 - error / aRadius );
        const double byFloor = m_minChord >= 2.0 * aRadius
                                       ? M_PI
                                       : 2.0 * std::asin( std::max( 0, m_minChord ) / ( 2.0 * aRadius ) );

        return std::min( m_arcStep, std::max( byError, byFloor ) );
    }

    /**
     * A curve's handles, each this fraction of the straight distance between its ends: 1/3
     * (the default) makes a fan straight on to its pads a smoothstep across, as the body's
     * spreads are.
     */
    double m_handle = 1.0 / 3.0;

    /**
     * The lanes open toward the pads as one delta: every net of a row of pads rides a curve
     * offset from one centre curve, its offset blending from its lane's to its pad's, so
     * neighbours turning together turn on concentric curves and the ones that shift sideways
     * spread as they go.  Off, each net gets its own curve, staggered as the staircase is.
     */
    bool m_delta = true;

    /**
     * In the delta, the net shifting furthest each way starts to spread at once; one shifting
     * less starts later, by this fraction of the fan's length times how much less it shifts
     * (0 to 0.9): a net leaving its neighbour has its room before the neighbour moves, so the
     * delta fits in less depth.  0 starts them all together.
     */
    double m_deltaStagger = 0.2;

    /**
     * What a curved fan's delta keeps beyond the spacing (width plus clearance) between
     * neighbours where they spread (IU).  Lanes at the track pitch keep only its headroom.
     */
    int m_spacingMargin = 0;

    /**
     * A curved fan's straight run out of its pad at least, beyond the track's half width and
     * the clearance clear of the pad's copper (IU): where it starts to turn.
     */
    int m_padRun = 0;

    /// The fan's corners rounded (curved style) when a shape other than the curve is taken:
    /// the radius each corner gets at most, in minimum radii.
    double m_cornerRadii = 4.0;

    /**
     * Curved: a net that no round shape, hop or walk brings to its pad takes the staircase's
     * shapes (a 45 degree turn, corners and all) rather than be left out.  Off, it is left out.
     */
    bool m_sharpFallback = true;

    /**
     * Walk a piece no shape or hop brings clean to its pad around what is in its way, with PNS
     * walkaround (BRAID_BUNDLE::PARAMS::m_fanWalk, at most BRAID_FAN::MAX_WALKS a fan; curved,
     * its corners rounded where they have the room).  Off, no walk.
     */
    bool m_walk = true;

    /**
     * The walk's budget, counted in work, never in time, so a walk gives the same path however
     * busy the machine is: at most this many obstacles walked around (each a step: the nearest
     * obstacle and the items touching it)...
     */
    int m_walkSteps = 10;

    /// ...and at most this many obstacle outlines walked around in all, every side tried.
    int m_walkHulls = 160;

    /// A walk that grows longer than this many times the path it started from is given up.
    double m_walkLength = 10.0;

    /// The walk sees the bundle's copper within this far of the path it starts from (IU: 2 mm).
    int m_walkMargin = 2000000;

    /**
     * The via fan: the nets of an end (or a peel) that must change layer to reach their pads
     * have their vias planned together, in staggered rows at via pitch (one row, a zig-zag of
     * two, or more: a dog-bone escape) in the free space between the body's end and the pads,
     * each via under its own pad's column as near as the spacing allows.  The pattern that
     * fits the board best is taken (every candidate probed).  Off, each net's via is found on
     * its own along its pad's way out, as before.
     */
    bool m_viaFan = true;

    /**
     * The most rows the via fan's pattern takes (1 to 4).  Two (a zig-zag) are as dense as
     * straight tracks between vias allow; more only stagger further.
     */
    int m_viaFanRows = 2;

    /// The via fan's patterns where the most vias fit are scored further (their tracks into
    /// the pads, the delta to them), at most this many: those checks cost.
    int m_viaFanCandidates = 6;

    /**
     * The via fan's rows stand as near the pads as their clearance allows; when they do not
     * fit there, they are tried further toward the body, a row step at a time back to the
     * lanes' ends, at most this many more times (the steps grow to cover the whole gap).
     */
    int m_viaFanShifts = 12;

    /// Room kept beyond the spacing between the via fan's vias, and around the track passing
    /// between two of them (IU).
    int m_viaFanMargin = 0;

    /**
     * Escape vias: a pad with no clean way in on the bundle's layers (deep in a pin field, an
     * LGA, a row behind others) is reached by a via beside it, between its neighbours (the
     * dog-bone), at most this many spots around it tried, toward the body first.  0: none.
     */
    int m_escapeSpots = 8;

    /**
     * Two rows of pads facing each other, in the same order, too close for a body with a fan
     * at each end (the body cramped, or a fan leaving nets out): no body, each net one curve
     * from pad to pad, the curves nested (a delta from row to row), when that connects more.
     */
    bool m_facingRows = true;

    /**
     * A via in the pad itself, when nothing beside it is free.  Off by default: allow it only
     * when the board already does it (filled, capped vias in pads).
     */
    bool m_viaInPad = false;

    /// A walked path is straightened where a shortcut is clear: at most this many tried.
    int m_walkShortcuts = 24;

    /**
     * The walk sees the bundle's tracks simplified within this (IU: 10 micrometres) and that much
     * wider each side: a curve's many short chords become a few.  The walked path is checked
     * against the copper as it is.
     */
    int m_walkTolerance = 10000;
};

} // namespace PNS

#endif // __PNS_BRAID_FAN_PARAMS_H
