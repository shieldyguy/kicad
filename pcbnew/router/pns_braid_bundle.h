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

#ifndef __PNS_BRAID_BUNDLE_H
#define __PNS_BRAID_BUNDLE_H

#include <memory>
#include <vector>

#include <geometry/shape_line_chain.h>
#include <math/vector2d.h>

#include "pns_braid_plan.h"

namespace PNS {

/**
 * Geometry of a static two-layer braid (milestone 3): start pads, end pads and a spine
 * become, per net, a run of tracks and vias from its start pad to its end pad.
 *
 * Pure: nets are plain ints, nothing here touches a board, so it runs headless.  No obstacles.
 *
 *   Lanes   are offsets from the spine by lane index times pitch, centred on the spine.  The
 *           spine's corners are rounded (segment-approximated arcs) so offset lanes never fold.
 *   Orders  the start lane order is the start pads' order across the first spine direction,
 *           the target order the end pads' order across the last one; BRAID_PLAN does the rest.
 *   Stages  one window per plan stage, one after another along the spine, on straight
 *           stretches only, between a runway at each end.  In a window the diving group drops
 *           to the back layer by a via at the window start, every net's lane moves from its
 *           lane before the stage to its lane after it (smoothstep, as the prototype's
 *           laneAt), and the group surfaces by a via at the window end.  The motion is held
 *           off the vias by a lead at both ends of the window, so every via sits where all
 *           lanes are still.
 *   Ends    a straight piece from each start pad to its lane at the bundle start, and from its
 *           lane at the bundle end to its end pad.  Real fanout is milestone 8.
 *
 * Nets sharing a layer never cross: the nets on the front layer through a stage keep their
 * relative order (BRAID_PLAN guarantees it), so do the nets of the diving group, and the lane
 * motion is a convex blend of two such orders.
 */
class BRAID_BUNDLE
{
public:
    struct PAD_END
    {
        VECTOR2I m_pos;
        int      m_net;
    };

    struct PARAMS
    {
        int m_trackWidth = 0;
        int m_clearance = 0;
        int m_viaDiameter = 0;
        int m_viaDrill = 0;
        int m_frontLayer = 0;   ///< The layer every net starts and ends on (PNS layer).
        int m_backLayer = 0;    ///< The layer the diving groups run on (PNS layer).
    };

    enum class PIECE_KIND
    {
        TRACK,
        VIA
    };

    struct PIECE
    {
        PIECE_KIND       m_kind = PIECE_KIND::TRACK;
        int              m_layer = 0;   ///< TRACK only.
        SHAPE_LINE_CHAIN m_line;        ///< TRACK only, straight segments.
        VECTOR2I         m_pos;         ///< VIA only.
    };

    /// One net from start pad to end pad: track, via, track, ... in order.
    struct RUN
    {
        int                m_net = -1;
        VECTOR2I           m_startPad;
        VECTOR2I           m_endPad;
        VECTOR2I           m_bodyStart;   ///< The net's lane at the bundle start.
        VECTOR2I           m_bodyEnd;     ///< The net's lane at the bundle end.
        std::vector<PIECE> m_pieces;
    };

    /// A stage window along the rounded spine, in arclength (IU).
    struct WINDOW
    {
        int    m_stage;
        double m_s0;
        double m_s1;
    };

    /**
     * @param aStart start pads, one per net.
     * @param aEnd end pads, one per net, the same nets as aStart.
     * @param aSpine the spine polyline, start first.
     */
    BRAID_BUNDLE( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                  const std::vector<VECTOR2I>& aSpine, const PARAMS& aParams );
    ~BRAID_BUNDLE();

    /// False with no nets, start and end not the same distinct nets, or a spine with no length.
    bool IsValid() const { return m_valid; }

    /**
     * False when the geometry had to give way: a corner got less than the full radius (its
     * segments were too short), or the stages did not fit on the straight stretches between
     * the runways and were squeezed.  The runs are still built, but spacing is not promised.
     */
    bool Fits() const { return m_fits; }

    /// The topology the geometry follows; null when invalid.
    const BRAID_PLAN* Plan() const { return m_plan.get(); }

    /// One run per net, in start-lane order.
    const std::vector<RUN>& Runs() const { return m_runs; }

    const RUN* RunOf( int aNet ) const;

    int ViaCount() const;

    /// Distance between neighbouring lanes.
    int Pitch() const { return m_pitch; }

    /// The rounded spine, start first.
    const std::vector<VECTOR2I>& RoundedSpine() const { return m_roundedSpine; }

    double Length() const { return m_length; }

    /// Straight stretch at each end of the spine where lanes hold still for the end pieces.
    double Runway() const { return m_runway; }

    const std::vector<WINDOW>& Windows() const { return m_windows; }

    /// Radius the spine's corners are rounded to.
    double CornerRadius() const { return m_radius; }

private:
    void   build( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                  const std::vector<VECTOR2I>& aSpine );
    void   roundSpine( const std::vector<VECTOR2D>& aSpine );
    void   layoutWindows();
    void   buildRuns( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd );

    double   laneAt( int aNet, double aS ) const;
    double   offsetOf( double aLane ) const;
    VECTOR2D pointAt( double aS, double aOffset ) const;
    VECTOR2D vertexAt( int aVertex, double aOffset ) const;

    PARAMS                      m_params;
    bool                        m_valid;
    bool                        m_fits;
    std::unique_ptr<BRAID_PLAN> m_plan;
    int                         m_lanes;
    int                         m_pitch;
    double                      m_radius;
    double                      m_length;
    double                      m_runway;
    double                      m_lead;

    // The rounded spine: vertices, per segment unit tangent and left normal, cumulative
    // arclength at each vertex, and whether a segment belongs to a rounded corner.
    std::vector<VECTOR2D>       m_path;
    std::vector<VECTOR2D>       m_tangent;
    std::vector<VECTOR2D>       m_normal;
    std::vector<double>         m_cum;
    std::vector<bool>           m_onArc;
    std::vector<VECTOR2I>       m_roundedSpine;

    std::vector<WINDOW>         m_windows;
    std::vector<RUN>            m_runs;
};

} // namespace PNS

#endif // __PNS_BRAID_BUNDLE_H
