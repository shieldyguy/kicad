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

#include "pns_braid_fan.h"

#include <algorithm>
#include <cmath>
#include <set>

#include <math/util.h>

namespace PNS {

namespace {

/// Most staggers tried per net and shape.
constexpr int MAX_STAGGERS = 24;

/// Staggers tried for each via spot of a hop.
constexpr int MAX_HOP_STAGGERS = 8;

/// Via spots tried out of the lane and near the pad, for a hop.
constexpr int MAX_VIA_SPOTS = 6;


VECTOR2D unitOf( const VECTOR2D& aV )
{
    const double n = aV.EuclideanNorm();
    return n > 0.0 ? aV / n : VECTOR2D( 0, 0 );
}


double crossOf( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


VECTOR2I grid( const VECTOR2D& aP )
{
    return VECTOR2I( KiROUND( aP.x ), KiROUND( aP.y ) );
}


/// The pad's own x axis.
VECTOR2D axisOf( const BRAID_BUNDLE::PAD_END& aPad )
{
    return VECTOR2D( std::cos( aPad.m_orient ), std::sin( aPad.m_orient ) );
}

} // namespace


BRAID_FAN::BRAID_FAN( const BRAID_BUNDLE::PARAMS& aParams, const VECTOR2D& aOrigin,
                      const VECTOR2D& aOut ) :
        m_params( aParams ),
        m_origin( aOrigin ),
        m_a( unitOf( aOut ) ),
        m_width( aParams.m_trackWidth ),
        m_clearance( aParams.m_clearance ),
        m_viaRadius( aParams.m_viaDiameter / 2 ),
        m_probes( 0 )
{
    m_n = VECTOR2D( -m_a.y, m_a.x );

    // The track runs straight out of its pad until its edge is a clearance clear of the pad's
    // face; the staircase steps by a quarter of the spacing
    m_escape = m_width / 2.0 + m_clearance;
    m_step = std::max( 1.0, ( m_width + m_clearance ) / 4.0 );
}


double BRAID_FAN::PadExtent( const PAD_END& aPad, const VECTOR2D& aDir )
{
    if( aPad.m_size.x <= 0 && aPad.m_size.y <= 0 )
        return 0.0;

    if( aPad.m_round )
        return aPad.m_size.x / 2.0;

    const VECTOR2D u = axisOf( aPad );
    const VECTOR2D v( -u.y, u.x );

    return std::abs( aPad.m_size.x / 2.0 * u.Dot( aDir ) )
           + std::abs( aPad.m_size.y / 2.0 * v.Dot( aDir ) );
}


double BRAID_FAN::PadDistance( const PAD_END& aPad, const SEG& aSeg )
{
    if( aPad.m_size.x <= 0 && aPad.m_size.y <= 0 )
        return aSeg.Distance( aPad.m_pos );

    if( aPad.m_round )
        return std::max( 0.0, aSeg.Distance( aPad.m_pos ) - aPad.m_size.x / 2.0 );

    const VECTOR2D c( aPad.m_pos );
    const VECTOR2D u = axisOf( aPad );
    const VECTOR2D v( -u.y, u.x );
    const double   hx = aPad.m_size.x / 2.0;
    const double   hy = aPad.m_size.y / 2.0;

    auto inside =
            [&]( const VECTOR2I& aP )
            {
                const VECTOR2D d = VECTOR2D( aP ) - c;
                return std::abs( d.Dot( u ) ) <= hx && std::abs( d.Dot( v ) ) <= hy;
            };

    if( inside( aSeg.A ) || inside( aSeg.B ) )
        return 0.0;

    const VECTOR2I corners[4] = { grid( c + u * hx + v * hy ), grid( c - u * hx + v * hy ),
                                  grid( c - u * hx - v * hy ), grid( c + u * hx - v * hy ) };
    double best = std::numeric_limits<double>::max();

    for( int k = 0; k < 4; k++ )
        best = std::min( best, (double) aSeg.Distance( SEG( corners[k], corners[( k + 1 ) % 4] ) ) );

    return best;
}


VECTOR2D BRAID_FAN::ExitOf( const PAD_END& aPad, const VECTOR2D& aToward, const VECTOR2D& aOut )
{
    const VECTOR2D straight = -unitOf( aOut );
    const int      sx = aPad.m_size.x;
    const int      sy = aPad.m_size.y;

    // A point, a circle or a square pad has no long axis: straight toward the body
    if( aPad.m_round || std::max( sx, sy ) <= 0
        || std::abs( sx - sy ) < 0.2 * std::max( sx, sy ) )
    {
        return straight;
    }

    VECTOR2D axis = axisOf( aPad );

    if( sy > sx )
        axis = VECTOR2D( -axis.y, axis.x );

    const double along = axis.Dot( unitOf( aToward ) );

    // The long axis across the way to the body (a pad row along it): straight toward the body
    if( std::abs( along ) < 0.3 )
        return straight;

    return along > 0.0 ? axis : -axis;
}


std::optional<BRAID_FAN::PIECE> BRAID_FAN::track( const std::vector<VECTOR2D>& aPts, int aLayer )
{
    std::vector<VECTOR2I> pts;

    for( const VECTOR2D& p : aPts )
    {
        const VECTOR2I g = grid( p );

        if( pts.empty() || pts.back() != g )
            pts.push_back( g );
    }

    // Vertices the track runs straight through go; a track turning back on itself is no track
    for( size_t i = 1; i + 1 < pts.size(); )
    {
        const VECTOR2D in = VECTOR2D( pts[i] - pts[i - 1] );
        const VECTOR2D out = VECTOR2D( pts[i + 1] - pts[i] );
        const double   turn = crossOf( unitOf( in ), unitOf( out ) );

        if( std::abs( turn ) < 1e-6 )
        {
            if( in.Dot( out ) < 0.0 )
                return std::nullopt;

            pts.erase( pts.begin() + i );
        }
        else
        {
            i++;
        }
    }

    if( pts.size() < 2 )
        return std::nullopt;

    PIECE piece;
    piece.m_kind = BRAID_BUNDLE::PIECE_KIND::TRACK;
    piece.m_layer = aLayer;
    piece.m_fan = true;

    for( const VECTOR2I& p : pts )
        piece.m_line.Append( p );

    return piece;
}


std::optional<std::vector<VECTOR2D>> BRAID_FAN::shaped( const VECTOR2D& aFrom, double aS,
                                                        const VECTOR2D& aDir, const VECTOR2D& aPad,
                                                        const VECTOR2D& aExit, double aTmin ) const
{
    const VECTOR2D q = aFrom + m_a * aS;
    const VECTOR2D r = aPad - q;
    const double   den = crossOf( aDir, aExit );

    if( std::abs( den ) < 1e-9 )
    {
        // Parallel: only straight in along the pad's own axis
        if( std::abs( crossOf( r, aDir ) ) < 2.0 && r.Dot( aDir ) >= aTmin && aExit.Dot( aDir ) < 0.0 )
            return std::vector<VECTOR2D>{ aFrom, q, aPad };

        return std::nullopt;
    }

    const double u = crossOf( r, aExit ) / den;
    const double t = crossOf( r, aDir ) / den;

    if( u < -0.5 || t < aTmin - 0.5 )
        return std::nullopt;

    return std::vector<VECTOR2D>{ aFrom, q, q + aDir * std::max( 0.0, u ), aPad };
}


std::vector<BRAID_FAN::FAN_PATH> BRAID_FAN::paths( const VECTOR2D& aFrom, const VECTOR2D& aTarget,
                                                   const VECTOR2D& aExit, double aTmin,
                                                   double aSFirst, bool aPrimaryOnly ) const
{
    std::vector<FAN_PATH> out;

    const VECTOR2D x = aTarget + aExit * aTmin;
    const double   across = ( x - aFrom ).Dot( m_n );
    const double   ahead = ( x - aFrom ).Dot( m_a );
    const double   side = across > 0.0 ? 1.0 : -1.0;
    const VECTOR2D diag = unitOf( m_a + m_n * side );

    // In line with the pad: one straight piece
    if( std::abs( across ) < m_width / 10.0 && ahead > 0.0 )
        out.push_back( { { aFrom, x, aTarget }, true, 0.0 } );

    // The staggers: from aSFirst on to where the diagonal would end right at the exit point,
    // then back below aSFirst
    const double        late = ahead - std::abs( across );
    double              step = m_step;
    std::vector<double> staggers;

    if( late > aSFirst && ( late - aSFirst ) / step > MAX_STAGGERS )
        step = ( late - aSFirst ) / MAX_STAGGERS;

    const int count = aPrimaryOnly ? MAX_HOP_STAGGERS : MAX_STAGGERS;

    for( int k = 0; k <= count; k++ )
    {
        const double s = aSFirst + k * step;

        if( k > 0 && s > std::max( late, aSFirst ) + step )
            break;

        staggers.push_back( s );
    }

    for( int k = 1; k <= 4 && aSFirst - k * step >= 0.0; k++ )
        staggers.push_back( aSFirst - k * step );

    for( double s : staggers )
    {
        if( std::optional<std::vector<VECTOR2D>> p = shaped( aFrom, s, diag, aTarget, aExit, aTmin ) )
            out.push_back( { std::move( *p ), true, s } );
    }

    // Direct: out of the lane, straight to the exit point, into the pad
    out.push_back( { { aFrom, x, aTarget }, false, 0.0 } );

    if( aPrimaryOnly )
        return out;

    // Other shapes: straight on until the pad's axis, square across, and back diagonally
    const VECTOR2D square = m_n * side;
    const VECTOR2D back = unitOf( -m_a + m_n * side );

    for( size_t k = 0; k < staggers.size(); k += 2 )
    {
        for( const VECTOR2D& dir : { m_a, square, back } )
        {
            if( std::optional<std::vector<VECTOR2D>> p = shaped( aFrom, staggers[k], dir, aTarget,
                                                                 aExit, aTmin ) )
            {
                out.push_back( { std::move( *p ), false, staggers[k] } );
            }
        }

        out.push_back( { { aFrom, aFrom + m_a * staggers[k], x, aTarget }, false, staggers[k] } );
    }

    return out;
}


bool BRAID_FAN::geometryClear( const std::vector<PIECE>& aPieces, int aNet ) const
{
    const int    trackGap = m_width + m_clearance;
    const int    viaTrackGap = m_viaRadius + m_width / 2 + m_clearance;
    const int    viaViaGap = 2 * m_viaRadius + m_clearance;
    const double padTrackGap = m_width / 2.0 + m_clearance;
    const double padViaGap = m_viaRadius + m_clearance;
    const int    front = m_params.m_frontLayer;
    const int    back = m_params.m_backLayer;

    auto hitsCopper =
            [&]( const COPPER& aCopper, const PIECE& aPiece ) -> bool
            {
                if( aCopper.m_net == aNet )
                    return false;

                const bool copperVia = aCopper.m_layer < 0;

                if( aPiece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    const int d = aCopper.m_seg.Distance( aPiece.m_pos );
                    return d < ( copperVia ? viaViaGap : viaTrackGap );
                }

                if( !copperVia && aCopper.m_layer != aPiece.m_layer )
                    return false;

                const SHAPE_LINE_CHAIN& line = aPiece.m_line;

                for( int k = 0; k < line.SegmentCount(); k++ )
                {
                    const SEG seg = line.CSegment( k );

                    if( copperVia ? seg.Distance( aCopper.m_seg.A ) < viaTrackGap
                                  : seg.Distance( aCopper.m_seg ) < trackGap )
                    {
                        return true;
                    }
                }

                return false;
            };

    auto hitsPad =
            [&]( const PAD_END& aPad, const PIECE& aPiece ) -> bool
            {
                if( aPad.m_net == aNet )
                    return false;

                if( aPiece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    return ( aPad.m_onFront || aPad.m_onBack )
                           && PadDistance( aPad, SEG( aPiece.m_pos, aPiece.m_pos ) ) < padViaGap;
                }

                const bool on = ( aPiece.m_layer == front && aPad.m_onFront )
                                || ( aPiece.m_layer == back && aPad.m_onBack );

                if( !on )
                    return false;

                for( int k = 0; k < aPiece.m_line.SegmentCount(); k++ )
                {
                    if( PadDistance( aPad, aPiece.m_line.CSegment( k ) ) < padTrackGap )
                        return true;
                }

                return false;
            };

    for( const PIECE& piece : aPieces )
    {
        if( m_region )
        {
            if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
            {
                if( !m_region->Contains( piece.m_pos ) )
                    return false;
            }
            else
            {
                for( int k = 0; k < piece.m_line.PointCount(); k++ )
                {
                    if( !m_region->Contains( piece.m_line.CPoint( k ) ) )
                        return false;
                }
            }
        }

        for( const PAD_END& pad : m_pads )
        {
            if( hitsPad( pad, piece ) )
                return false;
        }

        for( const COPPER& c : m_copper )
        {
            if( hitsCopper( c, piece ) )
                return false;
        }

        for( const COPPER& c : m_reserved )
        {
            if( hitsCopper( c, piece ) )
                return false;
        }

        for( const LAID& placed : m_placed )
        {
            if( placed.m_net == aNet )
                continue;

            for( const PIECE& other : placed.m_pieces )
            {
                if( other.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                {
                    if( hitsCopper( { placed.m_net, -1, SEG( other.m_pos, other.m_pos ) }, piece ) )
                        return false;

                    continue;
                }

                for( int k = 0; k < other.m_line.SegmentCount(); k++ )
                {
                    if( hitsCopper( { placed.m_net, other.m_layer, other.m_line.CSegment( k ) },
                                    piece ) )
                    {
                        return false;
                    }
                }
            }
        }
    }

    return true;
}


bool BRAID_FAN::trackClear( const SEG& aSeg, int aLayer, int aNet )
{
    const auto& probe = m_params.m_fanTrackBlocked ? m_params.m_fanTrackBlocked
                                                   : m_params.m_trackBlocked;

    if( !probe || aSeg.A == aSeg.B )
        return true;

    m_probes++;
    return !probe( aSeg, aLayer, aNet );
}


bool BRAID_FAN::viaClear( const VECTOR2I& aPos, int aNet )
{
    const auto& probe = m_params.m_fanViaBlocked ? m_params.m_fanViaBlocked
                                                 : m_params.m_viaBlocked;

    if( !probe )
        return true;

    m_probes++;
    return !probe( aPos, aNet );
}


bool BRAID_FAN::clear( const std::vector<PIECE>& aPieces, int aNet )
{
    if( !geometryClear( aPieces, aNet ) )
        return false;

    for( const PIECE& piece : aPieces )
    {
        if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
        {
            if( !viaClear( piece.m_pos, aNet ) )
                return false;

            continue;
        }

        for( int k = 0; k < piece.m_line.SegmentCount(); k++ )
        {
            if( !trackClear( piece.m_line.CSegment( k ), piece.m_layer, aNet ) )
                return false;
        }
    }

    return true;
}


BRAID_FAN::RESULT BRAID_FAN::place( const NET_END& aNet, double& aStagger )
{
    RESULT result;
    result.m_net = aNet.m_net;

    const PAD_END& pad = aNet.m_pad;
    const VECTOR2D lane( aNet.m_lane );
    const VECTOR2D p( pad.m_pos );
    const VECTOR2D exit = ExitOf( pad, m_origin - p, m_a );
    const double   tmin = PadExtent( pad, exit ) + m_escape;
    const int      front = m_params.m_frontLayer;
    const int      back = m_params.m_backLayer;
    const int      on = aNet.m_layer;
    const int      other = on == front ? back : front;

    auto padOn =
            [&]( int aLayer )
            {
                return aLayer == front ? pad.m_onFront : pad.m_onBack;
            };

    auto via =
            [&]( const VECTOR2D& aPos )
            {
                PIECE piece;
                piece.m_kind = BRAID_BUNDLE::PIECE_KIND::VIA;
                piece.m_pos = grid( aPos );
                piece.m_fan = true;
                return piece;
            };

    auto accept =
            [&]( std::vector<PIECE> aPieces, FAN_HOW aHow )
            {
                result.m_how = aHow;
                result.m_pieces = std::move( aPieces );
                return result;
            };

    // On the layer it arrives on: the 45 degree construction first, its stagger the smallest
    // from the last net's on that comes clean; then the other shapes
    // A pad far beyond the fan's reach: the construction at the stagger and the direct piece,
    // nothing more
    const bool far = ( p - lane ).EuclideanNorm() > m_reach;

    if( padOn( on ) )
    {
        int tried = 0;

        for( const FAN_PATH& c : paths( lane, p, exit, tmin, aStagger, far ) )
        {
            if( far && c.m_primary && tried++ > 0 )
                continue;

            std::optional<PIECE> piece = track( c.m_pts, on );

            if( !piece || !clear( { *piece }, aNet.m_net ) )
                continue;

            if( c.m_primary )
            {
                aStagger = std::max( aStagger, c.m_stagger );
                return accept( { *piece }, FAN_HOW::STRAIGHT );
            }

            return accept( { *piece }, FAN_HOW::SHAPED );
        }
    }

    if( far )
        return result;

    // A hop through the other layer
    const double viaStep = 2.0 * m_viaRadius + m_clearance;

    // A pad on the other layer only: along this layer to a via near the pad, then in
    if( padOn( other ) && !padOn( on ) )
    {
        for( int k = 0; k < MAX_VIA_SPOTS; k++ )
        {
            const double   tv = PadExtent( pad, exit ) + m_viaRadius + m_clearance + k * m_step * 2;
            const VECTOR2D v = p + exit * tv;

            for( const FAN_PATH& c : paths( lane, v, exit, 0.0, aStagger, true ) )
            {
                std::optional<PIECE> near = track( c.m_pts, on );
                std::optional<PIECE> in = track( { v, p }, other );

                if( !near || !in )
                    continue;

                std::vector<PIECE> pieces = { *near, via( v ), *in };

                if( clear( pieces, aNet.m_net ) )
                {
                    if( c.m_primary )
                        aStagger = std::max( aStagger, c.m_stagger );

                    return accept( std::move( pieces ), FAN_HOW::HOP );
                }
            }
        }
    }

    // Out of the lane by a via, along the other layer: onto the pad when it is there, else up
    // by a via near the pad
    for( int j = 0; j < MAX_VIA_SPOTS; j++ )
    {
        const VECTOR2D q = lane + m_a * ( std::max( 0.0, aStagger ) + j * viaStep / 2.0 );
        std::optional<PIECE> out = track( { lane, q }, on );

        if( padOn( other ) )
        {
            for( const FAN_PATH& c : paths( q, p, exit, tmin, 0.0, true ) )
            {
                std::optional<PIECE> run = track( c.m_pts, other );

                if( !run )
                    continue;

                std::vector<PIECE> pieces;

                if( out )
                    pieces.push_back( *out );

                pieces.push_back( via( q ) );
                pieces.push_back( *run );

                if( clear( pieces, aNet.m_net ) )
                    return accept( std::move( pieces ), FAN_HOW::HOP );
            }
        }
        else if( padOn( on ) )
        {
            for( int k = 0; k < MAX_VIA_SPOTS / 2; k++ )
            {
                const double   tv = PadExtent( pad, exit ) + m_viaRadius + m_clearance
                                    + k * m_step * 2;
                const VECTOR2D v = p + exit * tv;

                for( const FAN_PATH& c : paths( q, v, exit, 0.0, 0.0, true ) )
                {
                    std::optional<PIECE> run = track( c.m_pts, other );
                    std::optional<PIECE> in = track( { v, p }, on );

                    if( !run || !in )
                        continue;

                    std::vector<PIECE> pieces;

                    if( out )
                        pieces.push_back( *out );

                    pieces.push_back( via( q ) );
                    pieces.push_back( *run );
                    pieces.push_back( via( v ) );
                    pieces.push_back( *in );

                    if( clear( pieces, aNet.m_net ) )
                        return accept( std::move( pieces ), FAN_HOW::HOP );
                }
            }
        }
    }

    // Walked around what is in the way, on the layer it arrives on
    if( padOn( on ) && m_params.m_fanWalk && m_walks < MAX_WALKS )
    {
        m_walks++;

        // From the construction as it would be, else straight to the exit point
        std::vector<VECTOR2D> initial = { lane, p + exit * tmin, p };

        for( const FAN_PATH& c : paths( lane, p, exit, tmin, std::max( 0.0, aStagger ), true ) )
        {
            if( c.m_primary )
            {
                initial = c.m_pts;
                break;
            }
        }

        std::optional<PIECE> start = track( initial, on );

        if( start )
        {
            std::vector<COPPER> others = m_copper;

            for( const COPPER& c : m_reserved )
            {
                if( c.m_net != aNet.m_net )
                    others.push_back( c );
            }

            for( const LAID& placed : m_placed )
            {
                for( const PIECE& piece : placed.m_pieces )
                {
                    if( piece.m_kind == BRAID_BUNDLE::PIECE_KIND::VIA )
                    {
                        others.push_back( { placed.m_net, -1, SEG( piece.m_pos, piece.m_pos ) } );
                        continue;
                    }

                    for( int k = 0; k < piece.m_line.SegmentCount(); k++ )
                        others.push_back( { placed.m_net, piece.m_layer, piece.m_line.CSegment( k ) } );
                }
            }

            SHAPE_LINE_CHAIN walked = m_params.m_fanWalk( start->m_line, on, aNet.m_net, others );

            if( walked.PointCount() >= 2 )
            {
                std::vector<VECTOR2D> pts;

                if( walked.CPoint( 0 ) != aNet.m_lane )
                    pts.push_back( lane );

                for( int k = 0; k < walked.PointCount(); k++ )
                    pts.emplace_back( walked.CPoint( k ) );

                if( walked.CLastPoint() != pad.m_pos )
                    pts.push_back( p );

                std::optional<PIECE> piece = track( pts, on );

                if( piece && clear( { *piece }, aNet.m_net ) )
                    return accept( { *piece }, FAN_HOW::WALKED );
            }
        }
    }

    return result;
}


std::vector<BRAID_FAN::RESULT> BRAID_FAN::Build( const std::vector<NET_END>& aNets )
{
    std::vector<RESULT> results = attempt( aNets, {} );

    auto score =
            []( const std::vector<RESULT>& aResults )
            {
                int none = 0;
                int other = 0;

                for( const RESULT& r : aResults )
                {
                    none += r.m_how == FAN_HOW::NONE;
                    other += r.m_how != FAN_HOW::STRAIGHT;
                }

                return std::make_pair( none, other );
            };

    // A net left out may only have been crowded out by a neighbour that took another shape
    // first: once more with the nets left out going first, the better of the two kept
    std::set<int> first;

    for( const RESULT& r : results )
    {
        if( r.m_how == FAN_HOW::NONE )
            first.insert( r.m_net );
    }

    if( !first.empty() && first.size() < aNets.size() )
    {
        std::vector<RESULT> again = attempt( aNets, first );

        if( score( again ) < score( results ) )
            results = std::move( again );
    }

    return results;
}


std::vector<BRAID_FAN::RESULT> BRAID_FAN::attempt( const std::vector<NET_END>& aNets,
                                                   const std::set<int>& aFirst )
{
    std::vector<RESULT> results( aNets.size() );

    // Where each net must go across the fan, and the stubs kept free for it until it is placed:
    // out of its lane's end, and out of its pad
    struct ORDER
    {
        size_t m_index;
        double m_lane;
        double m_side;
    };

    std::vector<ORDER> straight, up, down;
    const double       stub = m_width + m_clearance;

    m_reserved.clear();
    m_placed.clear();
    m_walks = 0;

    for( size_t i = 0; i < aNets.size(); i++ )
    {
        const NET_END& net = aNets[i];
        const VECTOR2D p( net.m_pad.m_pos );
        const VECTOR2D exit = ExitOf( net.m_pad, m_origin - p, m_a );
        const VECTOR2D x = p + exit * ( PadExtent( net.m_pad, exit ) + m_escape );
        const double   lane = ( VECTOR2D( net.m_lane ) - m_origin ).Dot( m_n );
        const double   across = ( x - VECTOR2D( net.m_lane ) ).Dot( m_n );

        if( std::abs( across ) < m_width / 10.0 )
            straight.push_back( { i, lane, 0.0 } );
        else if( across > 0.0 )
            up.push_back( { i, lane, 1.0 } );
        else
            down.push_back( { i, lane, -1.0 } );

        m_reserved.push_back( { net.m_net, net.m_layer,
                                SEG( net.m_lane, grid( VECTOR2D( net.m_lane ) + m_a * stub ) ) } );

        if( net.m_pad.m_onFront )
            m_reserved.push_back( { net.m_net, m_params.m_frontLayer, SEG( net.m_pad.m_pos, grid( x ) ) } );

        if( net.m_pad.m_onBack )
            m_reserved.push_back( { net.m_net, m_params.m_backLayer, SEG( net.m_pad.m_pos, grid( x ) ) } );
    }

    // Each way, the net furthest along it turns first
    std::sort( up.begin(), up.end(),
               []( const ORDER& aA, const ORDER& aB ) { return aA.m_lane > aB.m_lane; } );
    std::sort( down.begin(), down.end(),
               []( const ORDER& aA, const ORDER& aB ) { return aA.m_lane < aB.m_lane; } );

    // The nets asked to go first, first, each in its own way's order
    std::vector<ORDER> early;

    for( std::vector<ORDER>* group : { &straight, &up, &down } )
    {
        for( auto it = group->begin(); it != group->end(); )
        {
            if( aFirst.count( aNets[it->m_index].m_net ) )
            {
                early.push_back( *it );
                it = group->erase( it );
            }
            else
            {
                ++it;
            }
        }
    }

    for( const std::vector<ORDER>* group : { &early, &straight, &up, &down } )
    {
        double stagger = 0.0;

        for( const ORDER& order : *group )
        {
            const NET_END& net = aNets[order.m_index];

            m_reserved.erase( std::remove_if( m_reserved.begin(), m_reserved.end(),
                                              [&]( const COPPER& aC )
                                              {
                                                  return aC.m_net == net.m_net;
                                              } ),
                              m_reserved.end() );

            RESULT result = place( net, stagger );

            if( result.m_how != FAN_HOW::NONE )
                m_placed.push_back( { net.m_net, result.m_pieces } );

            results[order.m_index] = std::move( result );
        }
    }

    return results;
}

} // namespace PNS
