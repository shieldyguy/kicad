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

#ifndef BRAID_QA_SHAPES_H
#define BRAID_QA_SHAPES_H

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include <geometry/seg.h>
#include <geometry/shape_arc.h>
#include <geometry/shape_line_chain.h>

#include <router/pns_braid_bundle.h>
#include <router/pns_braid_fan.h>

/**
 * The braid tests measure the copper as it is committed: a track piece's straight segments and
 * its arcs (BRAID_FAN_PARAMS::m_arcs) as arcs, not as the polyline a SHAPE_LINE_CHAIN draws an
 * arc with (whose chords sag a micrometre inside it).
 */
namespace BRAID_QA
{

/// One stroke of a track's centreline: a straight segment, or an arc (m_seg its chord).
struct STROKE
{
    SEG       m_seg;
    bool      m_isArc = false;
    SHAPE_ARC m_arc;
};


inline std::vector<STROKE> Strokes( const SHAPE_LINE_CHAIN& aLine )
{
    std::vector<STROKE> out;

    for( int k = 0; k < aLine.SegmentCount(); k++ )
    {
        if( !aLine.IsArcSegment( k ) )
            out.push_back( { aLine.CSegment( k ), false, SHAPE_ARC() } );
    }

    for( const SHAPE_ARC& arc : aLine.CArcs() )
        out.push_back( { SEG( arc.GetP0(), arc.GetP1() ), true, arc } );

    return out;
}


/// aLine's strokes in order along it, each arc once.
inline std::vector<STROKE> OrderedStrokes( const SHAPE_LINE_CHAIN& aLine )
{
    std::vector<STROKE> out;
    ssize_t             last = -1;

    for( int k = 0; k < aLine.SegmentCount(); k++ )
    {
        if( !aLine.IsArcSegment( k ) )
        {
            out.push_back( { aLine.CSegment( k ), false, SHAPE_ARC() } );
            last = -1;
            continue;
        }

        const ssize_t arc = aLine.ArcIndex( k );

        if( arc != last )
        {
            const SHAPE_ARC& a = aLine.Arc( arc );
            out.push_back( { SEG( a.GetP0(), a.GetP1() ), true, a } );
            last = arc;
        }
    }

    return out;
}


inline double Distance( const STROKE& aA, const STROKE& aB )
{
    VECTOR2I pa;
    VECTOR2I pb;
    int64_t  d2 = std::numeric_limits<int64_t>::max();

    if( !aA.m_isArc && !aB.m_isArc )
        return aA.m_seg.Distance( aB.m_seg );

    if( aA.m_isArc && aB.m_isArc )
        aA.m_arc.NearestPoints( aB.m_arc, pa, pb, d2 );
    else if( aA.m_isArc )
        aA.m_arc.NearestPoints( aB.m_seg, pa, pb, d2 );
    else
        aB.m_arc.NearestPoints( aA.m_seg, pb, pa, d2 );

    return std::sqrt( (double) d2 );
}


inline double Distance( const STROKE& aA, const VECTOR2I& aP )
{
    if( !aA.m_isArc )
        return aA.m_seg.Distance( aP );

    return ( VECTOR2D( aA.m_arc.NearestPoint( aP ) ) - VECTOR2D( aP ) ).EuclideanNorm();
}


/// A stroke's distance from a pad's copper: an arc by chords within 50 nm inside it, less that.
inline double PadDistance( const PNS::BRAID_BUNDLE::PAD_END& aPad, const STROKE& aStroke )
{
    if( !aStroke.m_isArc )
        return PNS::BRAID_FAN::PadDistance( aPad, aStroke.m_seg );

    constexpr int ERROR = 50;

    const SHAPE_LINE_CHAIN chords = aStroke.m_arc.ConvertToPolyline( ERROR );
    double                 best = std::numeric_limits<double>::max();

    for( int k = 0; k < chords.SegmentCount(); k++ )
        best = std::min( best, PNS::BRAID_FAN::PadDistance( aPad, chords.CSegment( k ) ) );

    return best - ERROR;
}


/// Every point of aLine where a straight segment meets another nearly in line (a vertex that
/// is not a corner, between two straights): the arcs' ends do not count.
inline bool RedundantVertex( const SHAPE_LINE_CHAIN& aLine, int aK )
{
    if( aK <= 0 || aK + 1 >= aLine.PointCount() )
        return false;

    if( aLine.IsArcSegment( aK - 1 ) || aLine.IsArcSegment( aK ) )
        return false;

    return SEG( aLine.CPoint( aK - 1 ), aLine.CPoint( aK + 1 ) ).Distance( aLine.CPoint( aK ) ) <= 0;
}

} // namespace BRAID_QA

#endif // BRAID_QA_SHAPES_H
