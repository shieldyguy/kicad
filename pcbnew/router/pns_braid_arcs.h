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

#ifndef __PNS_BRAID_ARCS_H
#define __PNS_BRAID_ARCS_H

#include <functional>
#include <vector>

#include <geometry/seg.h>
#include <geometry/shape_arc.h>
#include <math/box2.h>
#include <geometry/shape_line_chain.h>
#include <math/vector2d.h>

namespace PNS {

/**
 * A braid bundle's curves as KiCad's arc tracks (BRAID_FAN_PARAMS::m_arcs): a SHAPE_LINE_CHAIN
 * of arcs and lines, every joint an exact integer point both pieces share.
 *
 * An arc is three integer points (start, mid, end), as PCB_ARC is.  One that bows less than
 * STRAIGHT_SAGITTA off its chord, or spans less than MIN_ARC_CHORD, is a straight segment; so is
 * one wider than MAX_ARC_RADIUS (its centre would be off the board's integer range).
 *
 * Curves the bundle knows as functions (its ramps, the stage motion) are fitted with biarcs:
 * two arcs between points of the curve, tangent to it at both and to each other, halved until
 * every sample of the curve lies within the tolerance.  Curves known only as chords (the fans,
 * the peels, a walked piece) are fitted the same way through the chords' vertices, which lie on
 * the curve, tangents estimated from them; a vertex turning more than a corner's angle is a
 * corner, kept sharp.
 */
namespace BRAID_ARCS
{

/// An arc that bows less than this off its chord is a straight segment (IU).
constexpr double STRAIGHT_SAGITTA = 20.0;

/// An arc shorter than this, end to end, is a straight segment (IU).
constexpr double MIN_ARC_CHORD = 2000.0;

/// No arc wider than this (IU: a metre): a segment, or the curve halved again.
constexpr double MAX_ARC_RADIUS = 1e9;

/// A curve: its point at parameter aS (arclength along the bundle's spine).
using CURVE = std::function<VECTOR2D( double aS )>;

/// Append to aChain a straight segment to aEnd, merged with the straight it ends with when
/// they are one line.
void AppendLine( SHAPE_LINE_CHAIN& aChain, const VECTOR2I& aEnd );

/**
 * Append to aChain, which ends at the arc's start, the arc through aMid to aEnd (or a segment
 * when it is that straight, short or wide).  Nothing when aEnd is the chain's last point.
 */
void AppendArc( SHAPE_LINE_CHAIN& aChain, const VECTOR2I& aMid, const VECTOR2I& aEnd );

/**
 * Where biarcs along every one of aCurves must meet so each fits within aTolerance between
 * aS0 and aS1: aS0, the halvings needed, aS1.  Lanes moving together share their joints, so
 * neighbours fitted alike keep their spacing as the curves do.
 */
std::vector<double> Nodes( const std::vector<CURVE>& aCurves, double aS0, double aS1,
                           double aTolerance );

/**
 * Append to aChain, which ends at aCurve( aS0 ) on the grid, biarcs along aCurve to aEnd (on
 * the grid at aS1), within aTolerance of it, meeting at least at aNodes inside ( aS0, aS1 ).
 * aCurve is smooth on [ aLo, aHi ], the tangents worked out inside it.
 */
void AppendCurve( SHAPE_LINE_CHAIN& aChain, const CURVE& aCurve, double aS0, double aS1,
                  const VECTOR2I& aEnd, double aTolerance, const std::vector<double>& aNodes,
                  double aLo, double aHi );

/**
 * A chord polyline (its vertices on a smooth curve, turning at most aCornerTurn radians at a
 * vertex, more is a corner) as arcs and lines within aTolerance of every vertex and within
 * aTolerance plus aChordError (how far the chords stand off their curve; 0: aTolerance) of
 * every chord's middle.  No arc tighter than aMinRadius (0: any).  The ends stay where they are, leaving along
 * aStartTangent and arriving along aEndTangent when given (a unit vector within a corner's
 * angle of the first, last chord; zero: worked out from the chords).  A chain that already has
 * arcs is returned as it is.
 */
SHAPE_LINE_CHAIN FromChords( const SHAPE_LINE_CHAIN& aChords, double aTolerance,
                             double aMinRadius, double aCornerTurn,
                             const VECTOR2D& aStartTangent = VECTOR2D(),
                             const VECTOR2D& aEndTangent = VECTOR2D(),
                             double aChordError = 0.0 );

/// Arcs and straight segments in aChain (SHAPE_LINE_CHAIN::ShapeCount()).
int Pieces( const SHAPE_LINE_CHAIN& aChain );

/// A chain's straight segments and arcs, each with its box, for many distances.
struct STROKES
{
    explicit STROKES( const SHAPE_LINE_CHAIN& aChain );

    std::vector<SEG>              m_segs;
    std::vector<BOX2I>            m_segBoxes;
    std::vector<const SHAPE_ARC*> m_arcs;     ///< Into the chain: it outlives these.
    std::vector<BOX2I>            m_arcBoxes;
    std::vector<VECTOR2D>         m_centres;  ///< Each arc's.
    std::vector<double>           m_radii;
    BOX2I                         m_box;
};

/// The least distance between aA's and aB's centrelines where it is under aWithin (strokes
/// further apart are not measured); aWithin or more when none is that near.
double Distance( const STROKES& aA, const STROKES& aB, double aWithin );

/// The least distance from aP to aA's centreline where it is under aWithin; aWithin or more
/// when no stroke is that near.
double Distance( const STROKES& aA, const VECTOR2I& aP, double aWithin );

/// The least distance between the centrelines of aA and aB, their arcs as arcs (IU, to the
/// nanometre of the arcs' nearest points).
double Distance( const SHAPE_LINE_CHAIN& aA, const SHAPE_LINE_CHAIN& aB );

/// The least distance from aP to aChain's centreline, its arcs as arcs.
double Distance( const SHAPE_LINE_CHAIN& aChain, const VECTOR2I& aP );

/**
 * aChain as straight segments: its own, and its arcs as chords within aError of them (on the
 * inside: a chord is never further from the arc's centre than the arc).
 */
std::vector<SEG> Segments( const SHAPE_LINE_CHAIN& aChain, int aError );

} // namespace BRAID_ARCS

} // namespace PNS

#endif // __PNS_BRAID_ARCS_H
