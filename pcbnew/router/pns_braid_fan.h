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

#ifndef __PNS_BRAID_FAN_H
#define __PNS_BRAID_FAN_H

#include <limits>
#include <optional>
#include <set>
#include <vector>

#include <geometry/seg.h>
#include <math/box2.h>
#include <math/vector2d.h>

#include "pns_braid_bundle.h"

namespace PNS {

/**
 * The fan at one end of a braid bundle (milestone 8): per net, the pieces from its lane's end
 * on the body to its pad.
 *
 * Pure, as BRAID_BUNDLE: nets are ints, the board comes in through the bundle's callbacks.
 *
 * The lane order at an end is the pads' order across the spine there, so a fan without crossings
 * exists.  The frame is the bundle's at that end: a, out of the body toward the pads, and n
 * across it.  Each net's piece by construction:
 *
 *   leaves its pad along the pad's long axis, toward the bundle (a square or round pad: straight
 *   toward the body), at least a track and its clearance clear of the pad's copper;
 *   runs out of its lane's end along a for a stagger s;
 *   joins the two by one 45 degree diagonal (in the bundle's frame).
 *
 * Nets turning the same way are taken in the order of that way (the one furthest along it
 * first), each net's stagger the smallest, from the last one's on, that keeps its piece clear;
 * so diagonals run parallel and turn in a staircase.  Every candidate is checked by geometry
 * against every other net's copper (the body near the end, the fan pieces placed, the bundle's
 * pads, and a short reserved stub out of each lane end and pad not yet reached) and then against
 * the board by the probes.  When the construction does not come clean the fan tries, in turn:
 * other shapes on the same layer (straight on, square, direct, and other staggers); a hop to the
 * other layer (a via near the pad for a pad on the other layer only, else a via out of the lane
 * and a run on the other layer, landing on a through-hole pad there or surfacing by a via near
 * it); a walk around (PARAMS::m_fanWalk).  What still fails is left out, after one more go
 * with the nets left out placed first (a neighbour that took another shape may have crowded
 * them out); the better of the two goes.
 */
class BRAID_FAN
{
public:
    using PIECE = BRAID_BUNDLE::PIECE;
    using PAD_END = BRAID_BUNDLE::PAD_END;
    using COPPER = BRAID_BUNDLE::COPPER;
    using FAN_HOW = BRAID_BUNDLE::FAN_HOW;

    /// What one net needs at this end.
    struct NET_END
    {
        int      m_net = -1;
        VECTOR2I m_lane;        ///< Its lane's end on the body.
        int      m_layer = 0;   ///< The layer it arrives on there.
        PAD_END  m_pad;
    };

    struct RESULT
    {
        int                m_net = -1;
        FAN_HOW            m_how = FAN_HOW::NONE;
        std::vector<PIECE> m_pieces;   ///< Lane first, pad last; empty when left out.
    };

    /**
     * @param aParams the bundle's parameters: sizes, layers, probes.
     * @param aOrigin the spine's end point at this end of the body.
     * @param aOut unit, out of the body at this end toward the pads.
     */
    BRAID_FAN( const BRAID_BUNDLE::PARAMS& aParams, const VECTOR2D& aOrigin, const VECTOR2D& aOut );

    /// The bundle's copper of other nets near this end, kept clear of.
    void AddCopper( const COPPER& aCopper ) { m_copper.push_back( aCopper ); }

    /// Every bundle pad, both ends: kept clear of by other nets' pieces.
    void AddPad( const PAD_END& aPad ) { m_pads.push_back( aPad ); }

    /**
     * How far a fan reaches.  A pad further than aReach from its lane's end is a long way across
     * the board, not a fan: it gets the construction and the direct piece only, no other
     * shapes, hops or walk, which over that distance would cost more than a frame.  Unlimited
     * by default.
     */
    void SetReach( double aReach ) { m_reach = aReach; }

    /**
     * Keep every piece inside aRegion: the copper the fan is given (AddCopper()) is what lies
     * in it, so a piece outside could cross copper it was never shown.  Unbounded by default.
     */
    void SetRegion( const BOX2I& aRegion ) { m_region = aRegion; }

    /// At most this many walks around (PARAMS::m_fanWalk) per Build(); each costs milliseconds.
    static constexpr int MAX_WALKS = 1;

    /// Build every net's piece, in the order of aNets in the result.
    std::vector<RESULT> Build( const std::vector<NET_END>& aNets );

    /// Board probes made.
    int Probes() const { return m_probes; }

    /// Distance from aSeg to aPad's copper; 0 when they touch.
    static double PadDistance( const PAD_END& aPad, const SEG& aSeg );

    /// How far aPad's copper reaches from its centre along unit aDir.
    static double PadExtent( const PAD_END& aPad, const VECTOR2D& aDir );

    /// The direction a track leaves aPad in toward aToward: its long axis, else straight.
    static VECTOR2D ExitOf( const PAD_END& aPad, const VECTOR2D& aToward, const VECTOR2D& aOut );

private:
    struct LAID
    {
        int                m_net;
        std::vector<PIECE> m_pieces;
    };

    bool trackClear( const SEG& aSeg, int aLayer, int aNet );
    bool viaClear( const VECTOR2I& aPos, int aNet );
    bool clear( const std::vector<PIECE>& aPieces, int aNet );
    bool geometryClear( const std::vector<PIECE>& aPieces, int aNet ) const;

    /// A track piece on aLayer through aPts (grid points, duplicates and straight-through
    /// vertices dropped); nullopt for fewer than two distinct points.
    static std::optional<PIECE> track( const std::vector<VECTOR2D>& aPts, int aLayer );

    /**
     * From aFrom: out along a for aS, then along aDir until the ray out of aPad along aExit
     * (beyond aTmin from the pad's centre), then into the pad.  nullopt when they do not meet.
     */
    std::optional<std::vector<VECTOR2D>> shaped( const VECTOR2D& aFrom, double aS,
                                                 const VECTOR2D& aDir, const VECTOR2D& aPad,
                                                 const VECTOR2D& aExit, double aTmin ) const;

    struct FAN_PATH
    {
        std::vector<VECTOR2D> m_pts;
        bool                  m_primary;   ///< The 45 degree construction (or straight in line).
        double                m_stagger;   ///< How far it runs out of the lane before turning.
    };

    /// Candidate paths from aFrom to aTarget on one layer, best first.
    std::vector<FAN_PATH> paths( const VECTOR2D& aFrom, const VECTOR2D& aTarget,
                                  const VECTOR2D& aExit, double aTmin, double aSFirst,
                                  bool aPrimaryOnly ) const;

    RESULT place( const NET_END& aNet, double& aStagger );

    /// One go at every net, those in aFirst before the rest.
    std::vector<RESULT> attempt( const std::vector<NET_END>& aNets, const std::set<int>& aFirst );

    BRAID_BUNDLE::PARAMS m_params;
    VECTOR2D             m_origin;
    VECTOR2D             m_a;          ///< Out of the body.
    VECTOR2D             m_n;          ///< Across it, left of m_a.
    int                  m_width;
    int                  m_clearance;
    int                  m_viaRadius;
    double               m_escape;     ///< How far a track runs out of its pad before turning.
    double               m_step;       ///< Stagger step.
    double               m_reach = std::numeric_limits<double>::max();
    int                  m_walks = 0;
    std::optional<BOX2I> m_region;
    int                  m_probes;

    std::vector<COPPER>  m_copper;     ///< The body's and the other end's, fixed.
    std::vector<PAD_END> m_pads;
    std::vector<LAID>  m_placed;     ///< This end's pieces so far.
    std::vector<COPPER>  m_reserved;   ///< Stubs of the nets not yet placed.
};

} // namespace PNS

#endif // __PNS_BRAID_FAN_H
