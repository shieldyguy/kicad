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

#include "field_scene.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <functional>
#include <map>
#include <optional>

#include <base_units.h>
#include <board.h>
#include <board_design_settings.h>
#include <drc/drc_engine.h>
#include <footprint.h>
#include <geometry/shape_poly_set.h>
#include <i18n_utility.h>
#include <netclass.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_shape.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <string_utils.h>
#include <trigo.h>
#include <zone.h>


namespace
{

double mm( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


fp::V mmV( const VECTOR2I& aP )
{
    return fp::V( mm( aP.x ), mm( aP.y ) );
}


fp::V mmV( const VECTOR2D& aP )
{
    return fp::V( pcbIUScale.IUTomm( aP.x ), pcbIUScale.IUTomm( aP.y ) );
}


int iu( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


VECTOR2I iuV( const fp::V& aP )
{
    return VECTOR2I( KiROUND( pcbIUScale.mmToIU( aP.x ) ), KiROUND( pcbIUScale.mmToIU( aP.y ) ) );
}


std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


/// An arc through three points (mm), or a line when they are in a row.
fp::Prim arc3( const fp::V& aS, const fp::V& aM, const fp::V& aE )
{
    const double d = 2 * ( aS.x * ( aM.y - aE.y ) + aM.x * ( aE.y - aS.y ) + aE.x * ( aS.y - aM.y ) );

    if( std::fabs( d ) < 1e-12 )
        return fp::Prim::line( aS, aE );

    const double s2 = aS.x * aS.x + aS.y * aS.y;
    const double m2 = aM.x * aM.x + aM.y * aM.y;
    const double e2 = aE.x * aE.x + aE.y * aE.y;
    const fp::V  c( ( s2 * ( aM.y - aE.y ) + m2 * ( aE.y - aS.y ) + e2 * ( aS.y - aM.y ) ) / d,
                    ( s2 * ( aE.x - aM.x ) + m2 * ( aS.x - aE.x ) + e2 * ( aM.x - aS.x ) ) / d );

    return fp::Prim::arc_cse( c, aS, aE, fp::cross( aM - aS, aE - aM ) > 0 );
}


/// FNV-1a, for the scene's key.
struct HASH
{
    uint64_t h = 1469598103934665603ULL;

    void bytes( const void* aData, size_t aLen )
    {
        const uint8_t* c = static_cast<const uint8_t*>( aData );

        for( size_t i = 0; i < aLen; i++ )
        {
            h ^= c[i];
            h *= 1099511628211ULL;
        }
    }

    void d( double aX ) { bytes( &aX, sizeof aX ); }
    void i( int aX ) { bytes( &aX, sizeof aX ); }
    void s( const std::string& aS ) { bytes( aS.data(), aS.size() ); i( 0 ); }
    void v( const fp::V& aP ) { d( aP.x ); d( aP.y ); }

    void prim( const fp::Prim& aP )
    {
        i( aP.arc );
        v( aP.a );
        v( aP.b );

        if( aP.arc )
        {
            v( aP.c );
            d( aP.sw );
        }
    }
};


std::string sceneKey( const fp::Scene& aS )
{
    HASH h;

    for( const fp::Prim& p : aS.outline )
        h.prim( p );

    for( const std::string& name : aS.layer_names )
        h.s( name );

    h.s( aS.power_layer );
    h.s( aS.power_net );

    for( const std::vector<std::string>* pinned : { &aS.plane_nets, &aS.track_nets } )
    {
        h.i( (int) pinned->size() );

        for( const std::string& n : *pinned )
            h.s( n );
    }

    const fp::Rules& r = aS.rules;

    for( double x : { r.track, r.clearance, r.via, r.drill, r.edge, r.hole_clearance } )
        h.d( x );

    for( const fp::NetIn& n : aS.nets )
    {
        h.s( n.name );
        h.i( n.cls );
        h.d( n.width );
        h.d( n.clearance );
    }

    for( const fp::PadIn& p : aS.pads )
    {
        h.s( p.ref );
        h.s( p.num );
        h.s( p.net );

        for( double x : { p.x, p.y, p.fx, p.fy, p.w, p.h, p.r, p.clearance } )
            h.d( x );

        h.i( p.tht );
        h.i( p.back );
        h.i( p.kind );
        h.v( p.a );
        h.v( p.b );

        for( const fp::V& q : p.poly )
            h.v( q );
    }

    for( size_t k = 0; k < aS.hole_at.size(); k++ )
    {
        h.v( aS.hole_at[k] );
        h.d( aS.hole_d[k] );
    }

    for( const fp::Keepout& k : aS.keepouts )
    {
        h.i( k.layers );

        for( const fp::V& q : k.poly )
            h.v( q );
    }

    for( const fp::CopperIn& c : aS.copper )
    {
        h.i( c.layers );
        h.s( c.net );
        h.i( c.via );
        h.v( c.at );
        h.d( c.size );
        h.d( c.width );

        for( const fp::Prim& p : c.path.p )
            h.prim( p );
    }

    for( const std::string& m : aS.marked )
        h.s( m );

    for( const fp::PartIn& pt : aS.parts )
    {
        h.s( pt.ref );
        h.i( pt.fixed );
        h.d( pt.max_move );
        h.i( pt.back );
        h.i( pt.keep_clear );

        for( const fp::V& q : pt.courtyard )
            h.v( q );
    }

    const fp::Options& o = aS.opt;

    h.i( o.moves );
    h.i( o.keep_back_clear );
    h.d( o.budget_s );

    for( double x : { o.front_join, o.radius, o.fan_radius, o.fan_slope, o.tail_bias, o.via_cost } )
        h.d( x );

    for( double x : { o.plane_grow, o.plane_neck, o.plane_min_width, o.plane_background_width,
                      o.plane_bridge, o.plane_sliver, o.plane_close, o.plane_antipad_gap,
                      o.min_connection_width } )
        h.d( x );

    h.i( o.rounds );
    h.i( o.dogleg + 2 * o.either + 4 * o.front_hops + 8 * o.fan + 16 * o.tree );

    char text[24];
    snprintf( text, sizeof text, "%016llx", (unsigned long long) h.h );
    return text;
}


/// Edge.Cuts as lines and arcs (mm).
void addOutline( const PCB_SHAPE* aShape, std::vector<fp::Prim>& aOut )
{
    if( aShape->GetLayer() != Edge_Cuts )
        return;

    auto line = [&]( const VECTOR2I& a, const VECTOR2I& b )
                {
                    if( a != b )
                        aOut.push_back( fp::Prim::line( mmV( a ), mmV( b ) ) );
                };

    switch( aShape->GetShape() )
    {
    case SHAPE_T::SEGMENT:
        line( aShape->GetStart(), aShape->GetEnd() );
        break;

    case SHAPE_T::ARC:
        aOut.push_back( arc3( mmV( aShape->GetStart() ), mmV( aShape->GetArcMid() ),
                              mmV( aShape->GetEnd() ) ) );
        break;

    case SHAPE_T::RECTANGLE:
    {
        std::vector<VECTOR2I> c = aShape->GetRectCorners();

        for( size_t k = 0; k < c.size(); k++ )
            line( c[k], c[( k + 1 ) % c.size()] );

        break;
    }

    case SHAPE_T::CIRCLE:
    {
        const fp::V  c = mmV( aShape->GetStart() );
        const double r = mm( aShape->GetRadius() );

        aOut.push_back( fp::Prim::arc_ang( c, r, 0, dm::PI ) );
        aOut.push_back( fp::Prim::arc_ang( c, r, dm::PI, dm::PI ) );
        break;
    }

    case SHAPE_T::BEZIER:
    {
        const std::vector<VECTOR2I>& pts = aShape->GetBezierPoints();

        for( size_t k = 1; k < pts.size(); k++ )
            line( pts[k - 1], pts[k] );

        break;
    }

    default:
    {
        // Polygons: their outlines as lines
        const SHAPE_POLY_SET& poly = aShape->GetPolyShape();

        for( int o = 0; o < poly.OutlineCount(); o++ )
        {
            const SHAPE_LINE_CHAIN& chain = poly.COutline( o );

            for( int k = 0; k < chain.PointCount(); k++ )
                line( chain.CPoint( k ), chain.CPoint( ( k + 1 ) % chain.PointCount() ) );
        }

        break;
    }
    }
}


/// A rectangle's four corners (mm) round aCentre, turned by aAngle.
std::vector<fp::V> rectCorners( const VECTOR2I& aCentre, const VECTOR2D& aHalf,
                                const EDA_ANGLE& aAngle )
{
    std::vector<fp::V> out;

    for( auto [sx, sy] : { std::pair( -1, -1 ), std::pair( 1, -1 ), std::pair( 1, 1 ),
                           std::pair( -1, 1 ) } )
    {
        VECTOR2D q( sx * aHalf.x, sy * aHalf.y );
        RotatePoint( q, aAngle );
        out.push_back( mmV( VECTOR2D( aCentre ) + q ) );
    }

    return out;
}


/// A pad's copper on aLayer as the core's shape.
fp::PadIn padIn( const PAD* aPad, PCB_LAYER_ID aLayer, const FOOTPRINT* aFp )
{
    fp::PadIn      q;
    const VECTOR2I at = aPad->ShapePos( aLayer );
    const VECTOR2I size = aPad->GetSize( aLayer );
    const EDA_ANGLE angle = aPad->GetOrientation();

    q.ref = utf8( aFp->GetReference() );
    q.num = utf8( aPad->GetNumber() );
    q.net = aPad->GetNetCode() > 0 ? utf8( aPad->GetNetname() ) : std::string();
    q.x = mm( at.x );
    q.y = mm( at.y );
    q.fx = mm( aFp->GetPosition().x );
    q.fy = mm( aFp->GetPosition().y );
    q.w = mm( size.x );
    q.h = mm( size.y );
    q.tht = aPad->GetAttribute() == PAD_ATTRIB::PTH;

    switch( aPad->GetShape( aLayer ) )
    {
    case PAD_SHAPE::CIRCLE:
        q.kind = fp::PadIn::CIRCLE;
        q.a = fp::V( q.x, q.y );
        q.r = mm( size.x ) / 2;
        break;

    case PAD_SHAPE::OVAL:
    {
        if( size.x == size.y )
        {
            q.kind = fp::PadIn::CIRCLE;
            q.a = fp::V( q.x, q.y );
            q.r = mm( size.x ) / 2;
            break;
        }

        const bool wide = size.x > size.y;
        const double half = ( wide ? size.x - size.y : size.y - size.x ) / 2.0;
        VECTOR2D     d = wide ? VECTOR2D( half, 0 ) : VECTOR2D( 0, half );

        RotatePoint( d, angle );
        q.kind = fp::PadIn::OVAL;
        q.a = mmV( VECTOR2D( at ) - d );
        q.b = mmV( VECTOR2D( at ) + d );
        q.r = mm( std::min( size.x, size.y ) ) / 2;
        break;
    }

    case PAD_SHAPE::RECTANGLE:
        q.kind = fp::PadIn::POLY;
        q.poly = rectCorners( at, VECTOR2D( size ) / 2.0, angle );
        break;

    case PAD_SHAPE::ROUNDRECT:
        q.kind = fp::PadIn::POLY;
        q.poly = rectCorners( at, VECTOR2D( size ) / 2.0, angle );
        q.r = mm( aPad->GetRoundRectCornerRadius( aLayer ) );
        break;

    default:
    {
        // Trapezoids, chamfered and custom pads: the rectangle round their copper in the pad's
        // frame (the core takes a pad's axis from a rectangle's edges)
        const std::shared_ptr<SHAPE_POLY_SET>& poly = aPad->GetEffectivePolygon( aLayer,
                                                                                  ERROR_OUTSIDE );
        BOX2D box;
        bool  first = true;

        for( int o = 0; poly && o < poly->OutlineCount(); o++ )
        {
            const SHAPE_LINE_CHAIN& chain = poly->COutline( o );

            for( int k = 0; k < chain.PointCount(); k++ )
            {
                VECTOR2D p = VECTOR2D( chain.CPoint( k ) - at );
                RotatePoint( p, -angle );

                if( first )
                    box = BOX2D( p, VECTOR2D( 0, 0 ) );
                else
                    box.Merge( p );

                first = false;
            }
        }

        if( first )
            box = BOX2D( -VECTOR2D( size ) / 2.0, VECTOR2D( size ) );

        VECTOR2D centre = box.GetCenter();
        RotatePoint( centre, angle );

        const VECTOR2I c = at + VECTOR2I( KiROUND( centre.x ), KiROUND( centre.y ) );

        q.kind = fp::PadIn::POLY;
        q.poly = rectCorners( c, VECTOR2D( box.GetWidth(), box.GetHeight() ) / 2.0, angle );
        q.w = mm( KiROUND( box.GetWidth() ) );
        q.h = mm( KiROUND( box.GetHeight() ) );
        break;
    }
    }

    return q;
}


/// A polygon's first outline, mm.
std::vector<fp::V> outlineMm( const SHAPE_POLY_SET& aPoly, int aOutline )
{
    std::vector<fp::V>      out;
    const SHAPE_LINE_CHAIN& chain = aPoly.COutline( aOutline );

    for( int k = 0; k < chain.PointCount(); k++ )
        out.push_back( mmV( chain.CPoint( k ) ) );

    return out;
}


/// Space- or comma-separated words.
std::vector<wxString> words( const wxString& aText )
{
    std::vector<wxString> out;
    wxString              cur;

    for( wxUniChar c : aText )
    {
        if( c == ' ' || c == ',' || c == ';' || c == '\t' || c == '\n' )
        {
            if( !cur.IsEmpty() )
                out.push_back( cur );

            cur.clear();
        }
        else
        {
            cur += c;
        }
    }

    if( !cur.IsEmpty() )
        out.push_back( cur );

    return out;
}

} // namespace


// ---- Layers ----


FIELD_LAYERS FieldLayers( const BOARD* aBoard, const FIELD_SETTINGS& aSettings )
{
    FIELD_LAYERS out;

    if( !aBoard )
    {
        out.m_problem = _( "no board" );
        return out;
    }

    const LSEQ copper = aBoard->GetEnabledLayers().CuStack();

    if( copper.size() < 4 )
    {
        out.m_problem = wxString::Format( _( "the board has %d copper layers; a field needs 4 "
                                             "(parts, ground plane, lanes, hops)" ),
                                          (int) copper.size() );
        return out;
    }

    std::vector<PCB_LAYER_ID> inner;

    for( PCB_LAYER_ID layer : copper )
    {
        if( layer != F_Cu && layer != B_Cu )
            inner.push_back( layer );
    }

    auto named = [&]( const wxString& aName ) -> PCB_LAYER_ID
                 {
                     if( aName.IsEmpty() )
                         return UNDEFINED_LAYER;

                     PCB_LAYER_ID layer = aBoard->GetLayerID( aName );

                     if( layer == UNDEFINED_LAYER || !IsCopperLayer( layer )
                         || !aBoard->GetEnabledLayers().Contains( layer ) )
                     {
                         out.m_notes.push_back( wxString::Format( _( "no copper layer %s: the "
                                                                     "default is used" ),
                                                                  aName ) );
                         return UNDEFINED_LAYER;
                     }

                     return layer;
                 };

    auto pours = [&]( PCB_LAYER_ID aLayer )
                 {
                     std::vector<const ZONE*> out;

                     for( const ZONE* zone : aBoard->Zones() )
                     {
                         if( !zone->GetIsRuleArea() && !zone->IsTeardropArea()
                             && zone->IsOnLayer( aLayer ) && zone->GetNetCode() > 0 )
                         {
                             out.push_back( zone );
                         }
                     }

                     return out;
                 };

    auto hasPour = [&]( PCB_LAYER_ID aLayer ) { return !pours( aLayer ).empty(); };

    // The biggest pour on aLayer whose net aKeep takes; empty when none
    auto biggestPour = [&]( PCB_LAYER_ID aLayer, const std::function<bool( const wxString& )>& aKeep )
                       {
                           wxString net;
                           double   best = -1;

                           for( const ZONE* zone : pours( aLayer ) )
                           {
                               const double area = std::fabs( const_cast<ZONE*>( zone )->Outline()->Area() );

                               if( aKeep( zone->GetNetname() ) && area > best )
                               {
                                   best = area;
                                   net = zone->GetNetname();
                               }
                           }

                           return net;
                       };

    auto groundName = []( const wxString& aNet )
                      {
                          const wxString u = aNet.Upper();
                          return u.Contains( wxS( "GND" ) ) || u.Contains( wxS( "GROUND" ) )
                                 || u == wxS( "VSS" );
                      };

    // The ground's pour: the first inner layer with a pour of a ground net (else with any pour)
    wxString     groundNet;
    PCB_LAYER_ID groundPour = UNDEFINED_LAYER;

    for( bool anyNet : { false, true } )
    {
        for( PCB_LAYER_ID layer : inner )
        {
            if( groundPour != UNDEFINED_LAYER )
                break;

            const wxString net = biggestPour( layer, [&]( const wxString& n )
                                                     {
                                                         return anyNet || groundName( n );
                                                     } );

            if( !net.IsEmpty() )
            {
                groundNet = net;
                groundPour = layer;
            }
        }
    }

    // A power zone: the first inner layer (not the ground's) with a pour of another net
    PCB_LAYER_ID powerPour = UNDEFINED_LAYER;
    wxString     powerPourNet;

    for( PCB_LAYER_ID layer : inner )
    {
        if( layer == groundPour )
            continue;

        const wxString net = biggestPour( layer, [&]( const wxString& n )
                                                 {
                                                     return n != groundNet && !groundName( n );
                                                 } );

        if( !net.IsEmpty() )
        {
            powerPour = layer;
            powerPourNet = net;
            break;
        }
    }

    // The stack: named, else the power plane when there is a power zone
    out.m_stackByDefault = aSettings.m_stack != FIELD_STACK_LANES
                           && aSettings.m_stack != FIELD_STACK_POWER;
    out.m_powerStack = aSettings.m_stack == FIELD_STACK_POWER
                       || ( out.m_stackByDefault && powerPour != UNDEFINED_LAYER );

    PCB_LAYER_ID front = named( aSettings.m_front );
    PCB_LAYER_ID ground = named( aSettings.m_ground );
    PCB_LAYER_ID lane = named( aSettings.m_lane );
    PCB_LAYER_ID hop = named( aSettings.m_hop );
    PCB_LAYER_ID power = UNDEFINED_LAYER;

    if( front == UNDEFINED_LAYER )
        front = F_Cu;

    const PCB_LAYER_ID back = front == B_Cu ? F_Cu : B_Cu;

    if( out.m_powerStack )
    {
        // Hops share the parts' layer, lanes on the other outer layer
        if( hop == UNDEFINED_LAYER )
            hop = front;

        if( lane == UNDEFINED_LAYER )
            lane = back;
    }
    else if( hop == UNDEFINED_LAYER )
    {
        hop = back;
    }

    // The power plane's layer: the power zone's, unless the ground was named there
    const PCB_LAYER_ID keepFree = out.m_powerStack && powerPour != ground ? powerPour
                                                                          : UNDEFINED_LAYER;

    if( ground == UNDEFINED_LAYER )
    {
        if( groundPour != UNDEFINED_LAYER && groundPour != lane && groundPour != keepFree )
            ground = groundPour;

        if( ground == UNDEFINED_LAYER )
        {
            for( PCB_LAYER_ID layer : inner )
            {
                if( hasPour( layer ) && layer != lane && layer != keepFree )
                {
                    ground = layer;
                    break;
                }
            }
        }

        if( ground == UNDEFINED_LAYER )
        {
            for( PCB_LAYER_ID layer : inner )
            {
                if( aBoard->GetLayerType( layer ) == LT_POWER && layer != lane && layer != keepFree )
                {
                    ground = layer;
                    break;
                }
            }
        }

        if( ground == UNDEFINED_LAYER )
        {
            for( PCB_LAYER_ID layer : inner )
            {
                if( layer != lane && layer != keepFree )
                {
                    ground = layer;
                    break;
                }
            }

            if( ground == UNDEFINED_LAYER )
                ground = inner.front();

            out.m_notes.push_back( wxString::Format( _( "no inner layer holds a ground pour: "
                                                        "%s is taken as the ground plane" ),
                                                     aBoard->GetLayerName( ground ) ) );
        }
    }

    if( out.m_powerStack )
    {
        if( powerPour != UNDEFINED_LAYER && powerPour != ground && powerPour != lane )
        {
            power = powerPour;
        }
        else
        {
            for( PCB_LAYER_ID layer : inner )
            {
                if( layer != ground && layer != lane )
                {
                    power = layer;
                    break;
                }
            }
        }

        // Its rail: named, else the net of a zone already there, else the planner's (the
        // rail with the most pads)
        if( !aSettings.m_powerNet.IsEmpty() )
        {
            if( aBoard->FindNet( aSettings.m_powerNet ) )
                out.m_powerNet = aSettings.m_powerNet;
            else
                out.m_notes.push_back( wxString::Format( _( "no net %s: the power plane takes "
                                                            "the rail with the most pads" ),
                                                         aSettings.m_powerNet ) );
        }

        if( out.m_powerNet.IsEmpty() && power != UNDEFINED_LAYER )
        {
            out.m_powerNet = biggestPour( power, [&]( const wxString& n )
                                                 {
                                                     return n != groundNet && !groundName( n );
                                                 } );
        }
    }
    else if( lane == UNDEFINED_LAYER )
    {
        for( PCB_LAYER_ID layer : inner )
        {
            if( layer != ground && !hasPour( layer ) )
            {
                lane = layer;
                break;
            }
        }

        if( lane == UNDEFINED_LAYER )
        {
            for( PCB_LAYER_ID layer : inner )
            {
                if( layer != ground )
                {
                    lane = layer;
                    break;
                }
            }
        }
    }

    out.m_layer[FIELD_FRONT] = front;
    out.m_layer[FIELD_LANE] = lane;
    out.m_layer[FIELD_HOP] = hop;
    out.m_layer[FIELD_GROUND] = ground;
    out.m_power = power;

    auto name = [&]( PCB_LAYER_ID aLayer )
                {
                    return aLayer == UNDEFINED_LAYER ? wxString( _( "none" ) )
                                                     : aBoard->GetLayerName( aLayer );
                };

    if( out.m_powerStack )
    {
        // Parts and hops may share a layer; the rest each their own
        std::set<PCB_LAYER_ID> distinct = { front, lane, ground, power };

        if( distinct.size() != 4 || distinct.count( UNDEFINED_LAYER )
            || ( hop != front && ( hop == lane || hop == ground || hop == power
                                   || hop == UNDEFINED_LAYER ) ) )
        {
            out.m_problem = _( "the power-plane stack needs parts (and hops), lanes, the ground "
                               "plane and the power plane on four different copper layers" );
        }

        out.m_stackWhy = wxString::Format( _( "Power plane on %s; lanes on %s, hops on %s, ground "
                                              "plane %s" ),
                                           name( power ), name( lane ), name( hop ),
                                           name( ground ) );

        if( out.m_stackByDefault )
        {
            out.m_stackWhy += wxString::Format( _( " (the default: the board has a %s zone on "
                                                   "%s)" ),
                                                powerPourNet, name( powerPour ) );
        }
    }
    else
    {
        std::set<PCB_LAYER_ID> distinct( std::begin( out.m_layer ), std::end( out.m_layer ) );

        if( distinct.size() != 4 || distinct.count( UNDEFINED_LAYER ) )
            out.m_problem = _( "the four roles (parts, ground plane, lanes, hops) need four different "
                               "copper layers" );

        out.m_stackWhy = wxString::Format( _( "Lanes on %s, hops on %s, ground plane %s, rails "
                                              "routed" ),
                                           name( lane ), name( hop ), name( ground ) );

        if( out.m_stackByDefault )
            out.m_stackWhy += _( " (the default: no inner layer holds a zone of a power net)" );
    }

    return out;
}


// ---- The scene ----


namespace
{

/// A stroke's points in mm, those closer than a micron taken as one.
std::vector<fp::V> strokePoints( const FIELD_SHAPE& aShape )
{
    std::vector<fp::V> pts;

    for( const VECTOR2I& p : aShape.m_points )
    {
        fp::V q = mmV( p );

        if( pts.empty() || fp::dist( pts.back(), q ) > 1e-3 )
            pts.push_back( q );
    }

    return pts;
}


/// The radius a stroke's corners are rounded at (0: smooth through its points).  A band needs
/// straight runs (its funnel lands on the first one): never smooth.
double strokeBend( const FIELD_SHAPE& aShape, const FIELD_SETTINGS& aSettings )
{
    double r = aShape.m_bend >= 0 ? aShape.m_bend : aSettings.m_bendRadius;

    if( aShape.IsBand() && r <= 0 )
        r = 2.0;

    return r;
}


/// A stroke's curve as the core takes it: a line (two points), a polyline with its corners
/// rounded, or a smooth curve through the points.
void strokeCurve( const std::vector<fp::V>& aPts, double aBend, std::vector<fp::Prim>& aPieces,
                  std::vector<fp::V>& aPolyline, double& aRadius, std::vector<fp::V>& aPoints )
{
    if( aPts.size() == 2 )
    {
        aPieces.push_back( fp::Prim::line( aPts[0], aPts[1] ) );
    }
    else if( aBend > 0 )
    {
        aPolyline = aPts;
        aRadius = aBend;
    }
    else
    {
        aPoints = aPts;
    }
}


/// The pads of a net on aBoard (not NPTH), in the board's footprint and pad order.
std::vector<const PAD*> netPads( const BOARD* aBoard, const wxString& aNet )
{
    std::vector<const PAD*> out;

    for( const FOOTPRINT* foot : aBoard->Footprints() )
    {
        for( const PAD* pad : foot->Pads() )
        {
            if( pad->GetNetCode() > 0 && pad->GetAttribute() != PAD_ATTRIB::NPTH
                && pad->GetNetname() == aNet )
            {
                out.push_back( pad );
            }
        }
    }

    return out;
}


/// The distance from aQ to a polyline, and the side (+1 left of it, as fp::perp turns) and
/// how far along it the nearest point is.
double polyDist( const std::vector<fp::V>& aPts, const fp::V& aQ, double* aSide = nullptr,
                 double* aAlong = nullptr )
{
    double best = 1e300, side = 1, along = 0, run = 0;

    for( size_t k = 1; k < aPts.size(); k++ )
    {
        const fp::V  a = aPts[k - 1];
        const fp::V  d = aPts[k] - a;
        const double len = fp::norm( d );

        if( len < 1e-9 )
            continue;

        const fp::V  u = d * ( 1.0 / len );
        const double t = std::clamp( fp::dot( aQ - a, u ), 0.0, len );
        const double dd = fp::dist( aQ, a + u * t );

        if( dd < best )
        {
            best = dd;
            side = fp::dot( aQ - a, fp::perp( u ) ) >= 0 ? 1.0 : -1.0;
            along = run + t;
        }

        run += len;
    }

    if( aSide )
        *aSide = side;

    if( aAlong )
        *aAlong = along;

    return best;
}


/**
 * Where a band's nets end, read from their pads and the stroke (no part is stored): each net's
 * pin at the hub (its pad nearest the hub), the hub's part (the part most of those pins are
 * on), the part the band ends on (its fan's), and the part each peeled net leaves the band for.
 */
struct BAND_ENDS
{
    std::vector<wxString>          m_nets;      ///< The band's nets with pads (signals only
                                                ///< when the scene is known).
    std::map<wxString, const PAD*> m_hubPin;
    const FOOTPRINT*               m_hubPart = nullptr;
    const FOOTPRINT*               m_endPart = nullptr;
    std::map<wxString, const PAD*> m_peelPad;   ///< A peeled net: the pad it leaves for.
    std::map<wxString, std::vector<const PAD*>> m_pads;   ///< Each net's pads.
};


/// How far the stroke's end may be from the box of a part's band pads (outside its courtyard)
/// for the band to end on that part.
constexpr double END_REACH_MM = 5.0;


BAND_ENDS bandEnds( const FIELD_SHAPE& aShape, const FIELD_DEF& aDef, const BOARD* aBoard,
                    const FIELD_SCENE* aScene, const std::vector<fp::V>& aPts )
{
    BAND_ENDS out;

    if( !aBoard || aPts.size() < 2 )
        return out;

    const int   hub = aDef.Find( aShape.m_from );
    const fp::V P = hub >= 0 && !aDef.m_shapes[hub].m_points.empty()
                            ? mmV( aDef.m_shapes[hub].m_points.front() )
                            : aPts.front();
    const fp::V end = aPts.back();

    std::set<wxString> signals;

    if( aScene )
        signals.insert( aScene->m_signals.begin(), aScene->m_signals.end() );

    std::map<wxString, std::vector<const PAD*>> pads;

    for( const wxString& net : aShape.m_bandNets )
    {
        if( aScene && !signals.count( net ) )
            continue;

        std::vector<const PAD*> p = netPads( aBoard, net );

        if( p.empty() )
            continue;

        // Its pin at the hub: its pad nearest the hub
        const PAD* pin = nullptr;
        double     best = 1e300;

        for( const PAD* pad : p )
        {
            const double d = fp::dist( mmV( pad->GetPosition() ), P );

            if( d < best )
            {
                best = d;
                pin = pad;
            }
        }

        out.m_nets.push_back( net );
        out.m_hubPin[net] = pin;
        pads[net] = std::move( p );
    }

    // The hub's part: the most hub pins (the nearest to the hub of those level)
    {
        std::map<const FOOTPRINT*, int> count;

        for( const auto& [net, pin] : out.m_hubPin )
            count[pin->GetParentFootprint()]++;

        int    most = 0;
        double near = 1e300;

        for( const auto& [foot, n] : count )
        {
            const double d = fp::dist( mmV( foot->GetPosition() ), P );

            if( foot && ( n > most || ( n == most && d < near ) ) )
            {
                most = n;
                near = d;
                out.m_hubPart = foot;
            }
        }
    }

    // The part it ends on: of the parts holding the far end of a riding (not peeled) net, those
    // under the stroke's end or within reach of it, the one with the most of the band's nets
    // (the nearest of those level)
    struct CAND
    {
        int   nets = 0;
        BOX2I box;
    };

    std::map<const FOOTPRINT*, CAND> cands;

    for( const wxString& net : out.m_nets )
    {
        if( aShape.IsPeeled( net ) )
            continue;

        std::set<const FOOTPRINT*> counted;

        for( const PAD* pad : pads[net] )
        {
            const FOOTPRINT* foot = pad->GetParentFootprint();

            if( pad == out.m_hubPin[net] || !foot || foot == out.m_hubPart )
                continue;

            CAND& c = cands[foot];

            if( counted.insert( foot ).second )
                c.nets++;

            if( c.box.GetWidth() == 0 && c.box.GetHeight() == 0 && c.box.GetOrigin() == VECTOR2I() )
                c.box = pad->GetBoundingBox();
            else
                c.box.Merge( pad->GetBoundingBox() );
        }
    }

    const VECTOR2I   endIU( iu( end.x ), iu( end.y ) );
    const FOOTPRINT* under = FieldFootprintAt( aBoard, endIU );
    double           bestDist = 1e300;
    int              most = 0;

    for( const auto& [foot, c] : cands )
    {
        const double d = mm( KiROUND( c.box.Distance( endIU ) ) );

        if( foot != under && d > END_REACH_MM )
            continue;

        if( c.nets > most || ( c.nets == most && d < bestDist ) )
        {
            most = c.nets;
            bestDist = d;
            out.m_endPart = foot;
        }
    }

    // A peeled net leaves for its pad nearest the band (not its hub pin, not on the end part)
    for( const wxString& net : out.m_nets )
    {
        if( !aShape.IsPeeled( net ) )
            continue;

        const PAD* best = nullptr;
        double     bestD = 1e300;

        for( const PAD* pad : pads[net] )
        {
            if( pad == out.m_hubPin[net] || pad->GetParentFootprint() == out.m_endPart )
                continue;

            const double d = polyDist( aPts, mmV( pad->GetPosition() ) );

            if( d < bestD )
            {
                bestD = d;
                best = pad;
            }
        }

        if( best )
            out.m_peelPad[net] = best;
    }

    out.m_pads = std::move( pads );
    return out;
}


/**
 * A band's stroke trimmed back from its end part: its end aFan before the part's first row of
 * the pads it shares with the hub's part, so the fan has room to spread the lanes across the
 * pads.  aFan from the shape, else from how far the pads spread across the stroke.
 */
void trimForFan( const FIELD_SHAPE& aShape, const BAND_ENDS& aEnds, std::vector<fp::V>& aPts )
{
    if( aPts.size() < 2 || !aEnds.m_endPart )
        return;

    // The hub's part's nets: the pads the fan measures
    std::set<wxString> hubNets;

    if( aEnds.m_hubPart )
    {
        for( const PAD* pad : aEnds.m_hubPart->Pads() )
        {
            if( pad->GetNetCode() > 0 )
                hubNets.insert( pad->GetNetname() );
        }
    }

    const fp::V p1 = aPts.back();
    const fp::V t1 = fp::unit( aPts.back() - aPts[aPts.size() - 2] );
    const fp::V n1 = fp::perp( t1 );
    double      dmin = 1e300, spread = 0;

    for( const PAD* pad : aEnds.m_endPart->Pads() )
    {
        if( pad->GetNetCode() <= 0 || ( !hubNets.empty() && !hubNets.count( pad->GetNetname() ) ) )
            continue;

        const fp::V q = mmV( pad->GetPosition() );
        dmin = std::min( dmin, fp::dot( q - p1, t1 ) );
        spread = std::max( spread, std::fabs( fp::dot( q - p1, n1 ) ) );
    }

    if( dmin > 1e299 )
        return;

    const double fan = aShape.m_fan >= 0 ? aShape.m_fan : std::clamp( 1.2 * spread, 3.0, 30.0 );
    double       trim = fan - dmin;

    // Back along the stroke from its end, a point or more if need be
    while( trim > 0 && aPts.size() >= 2 )
    {
        const double last = fp::dist( aPts[aPts.size() - 2], aPts.back() );

        if( trim < last - 0.5 || aPts.size() == 2 )
        {
            const double keep = std::max( 0.5, last - trim );
            const fp::V  a = aPts[aPts.size() - 2];

            aPts.back() = a + fp::unit( aPts.back() - a ) * keep;
            break;
        }

        trim -= last;
        aPts.pop_back();
    }
}


/**
 * A band's nets in their order across the band: the riding nets in their order across the end
 * part's pads as the band arrives (aPts' last direction; the near row first where two pads are
 * level); peeled nets outermost on the side their pad is on, the first the band passes
 * outermost (they leave it first); a net with neither by its pad nearest the band's end.  The
 * planner reads the order from the other side when that crosses less.
 */
std::vector<std::string> bandOrder( const FIELD_SHAPE& aShape, const BAND_ENDS& aEnds,
                                    const std::vector<fp::V>& aPts )
{
    const std::set<wxString> band( aEnds.m_nets.begin(), aEnds.m_nets.end() );
    const fp::V              p1 = aPts.back();
    const fp::V              t1 = fp::unit( aPts.back() - aPts[aPts.size() - 2] );
    const fp::V              n1 = fp::perp( t1 );

    struct ROW
    {
        double      lat, depth;
        std::string net;
    };

    std::vector<ROW>   rows;
    std::set<wxString> seen;

    if( aEnds.m_endPart )
    {
        for( const PAD* pad : aEnds.m_endPart->Pads() )
        {
            const wxString net = pad->GetNetname();

            if( pad->GetNetCode() <= 0 || !band.count( net ) || seen.count( net ) )
                continue;

            seen.insert( net );

            const fp::V q = mmV( pad->GetPosition() );
            rows.push_back( { fp::dot( q - p1, n1 ), fp::dot( q - p1, t1 ), utf8( net ) } );
        }
    }

    // Peeled nets, part by part in the order the band's peels name them, each part's pads in
    // their order
    std::vector<const FOOTPRINT*> parts;

    for( const FIELD_PEEL& peel : aShape.m_peels )
    {
        for( const wxString& net : peel.m_nets )
        {
            auto it = aEnds.m_peelPad.find( net );

            if( it != aEnds.m_peelPad.end()
                && std::find( parts.begin(), parts.end(), it->second->GetParentFootprint() )
                           == parts.end() )
            {
                parts.push_back( it->second->GetParentFootprint() );
            }
        }
    }

    for( const FOOTPRINT* part : parts )
    {
        for( const PAD* pad : part->Pads() )
        {
            const wxString net = pad->GetNetname();
            auto           it = aEnds.m_peelPad.find( net );

            if( pad->GetNetCode() <= 0 || it == aEnds.m_peelPad.end()
                || it->second->GetParentFootprint() != part || seen.count( net ) )
            {
                continue;
            }

            seen.insert( net );

            double side = 1, along = 0;
            polyDist( aPts, mmV( pad->GetPosition() ), &side, &along );
            rows.push_back( { side * ( 1e6 - along ), 0.0, utf8( net ) } );
        }
    }

    // The rest: by their pad nearest the band's end (not the hub pin)
    for( const wxString& net : aEnds.m_nets )
    {
        if( seen.count( net ) )
            continue;

        seen.insert( net );

        const PAD* hubPin = aEnds.m_hubPin.at( net );
        double     best = 1e300;
        fp::V      at = p1;

        for( const PAD* pad : aEnds.m_pads.at( net ) )
        {
            if( pad == hubPin )
                continue;

            const fp::V  q = mmV( pad->GetPosition() );
            const double d = fp::dist( q, p1 );

            if( d < best )
            {
                best = d;
                at = q;
            }
        }

        rows.push_back( { fp::dot( at - p1, n1 ), fp::dot( at - p1, t1 ), utf8( net ) } );
    }

    std::sort( rows.begin(), rows.end(),
               []( const ROW& a, const ROW& b )
               {
                   if( std::fabs( a.lat - b.lat ) > 1e-3 )
                       return a.lat > b.lat;

                   return a.depth < b.depth;
               } );

    std::vector<std::string> out;

    for( const ROW& r : rows )
        out.push_back( r.net );

    return out;
}

} // namespace


bool FieldChart( const FIELD_DEF& aDef, fp::ChartSpec& aOut, wxString* aWhy )
{
    const FIELD_SHAPE* shape = aDef.Planned();

    if( !shape )
    {
        if( aWhy )
            *aWhy = _( "nothing drawn: drop a hub or draw a stroke" );

        return false;
    }

    aOut = fp::ChartSpec();

    if( shape->m_kind == FIELD_SHAPE::KIND::HUB )
    {
        aOut.type = "hub";
        aOut.at = mmV( shape->m_points.front() );
        aOut.R0 = std::max( 0.5, aDef.m_settings.m_hubRadius );
        return true;
    }

    const std::vector<fp::V> pts = strokePoints( *shape );

    if( pts.size() < 2 )
    {
        if( aWhy )
            *aWhy = _( "the stroke has no length" );

        return false;
    }

    aOut.type = "stroke";
    strokeCurve( pts, strokeBend( *shape, aDef.m_settings ), aOut.pieces, aOut.polyline,
                 aOut.radius, aOut.points );
    return true;
}


bool FieldShapes( const FIELD_DEF& aDef, FIELD_SHAPES& aOut, wxString* aWhy, const BOARD* aBoard,
                  const FIELD_SCENE* aScene )
{
    const fp::Rules* aRules = aScene ? &aScene->m_scene.rules : nullptr;

    aOut = FIELD_SHAPES();

    std::vector<const FIELD_SHAPE*> shapes;

    for( const FIELD_SHAPE& shape : aDef.m_shapes )
    {
        if( shape.Complete() && ( shape.IsHub() || strokePoints( shape ).size() >= 2 ) )
            shapes.push_back( &shape );
    }

    if( shapes.empty() )
    {
        if( aWhy )
        {
            *aWhy = aDef.m_shapes.empty() ? _( "nothing drawn: drop a hub or draw a stroke" )
                                          : _( "the stroke has no length" );
        }

        return false;
    }

    // A lone hub or open stroke: the chart, as the first version planned it
    const FIELD_SHAPE& first = *shapes.front();

    if( shapes.size() == 1 && first.m_inner < 0 && !first.IsBand() && !first.m_roundStart
        && !first.m_roundEnd && !first.IsTail() )
    {
        aOut.m_field = false;
        return FieldChart( aDef, aOut.m_chart, aWhy );
    }

    aOut.m_field = true;

    fp::FieldSpec& spec = aOut.m_spec;
    const FIELD_SETTINGS& st = aDef.m_settings;

    spec.blend = std::max( 0.0, aDef.m_blend );
    spec.least_radius = std::max( 0.05, st.m_minRadius );

    // A banded hub's part, found from its band's pins (its inner zone keeps off that part)
    std::map<std::string, const FOOTPRINT*> hubParts;

    for( const FIELD_SHAPE* shape : shapes )
    {
        fp::ShapeSpec s;
        s.id = utf8( shape->m_id );
        s.inner = shape->m_inner;
        s.strength = shape->m_strength > 0 ? shape->m_strength : 1.0;

        if( shape->IsHub() )
        {
            s.type = "hub";
            s.at = mmV( shape->m_points.front() );
            s.R0 = std::max( 0.5, st.m_hubRadius );
            spec.shapes.push_back( s );
            continue;
        }

        s.type = "stroke";

        std::vector<fp::V> pts = strokePoints( *shape );
        const bool         band = shape->IsBand();
        BAND_ENDS          ends;

        // A band: where its nets end, from their pads; it stops short of its end part, leaving
        // room for the fan
        if( band && aBoard )
        {
            ends = bandEnds( *shape, aDef, aBoard, aScene, pts );
            trimForFan( *shape, ends, pts );

            if( ends.m_hubPart )
                hubParts[utf8( shape->m_from )] = ends.m_hubPart;
        }

        strokeCurve( pts, strokeBend( *shape, st ), s.pieces, s.polyline, s.radius, s.points );

        // Ends: a tail's first is round round its hub; free ends as the stroke's toggle says
        s.round0 = shape->IsTail() || shape->m_roundStart;
        s.round1 = shape->m_roundEnd;

        if( band )
        {
            s.band.on = true;
            s.band.fit = true;
            s.band.pitch = std::max( 0.0, shape->m_bandPitch );

            // Its nets: those named, in their order across the band (without the board, as
            // named)
            if( aBoard && pts.size() >= 2 )
            {
                s.band.nets = bandOrder( *shape, ends, pts );
            }
            else
            {
                for( const wxString& net : shape->m_bandNets )
                    s.band.nets.push_back( utf8( net ) );
            }

            // Rings round the hub peel off into the band ...
            fp::GatherSpec rings;
            rings.id = s.id + ":rings";
            rings.from = utf8( shape->m_from );
            rings.to = s.id;
            rings.ring_pitch = std::max( 0.0, shape->m_ringPitch );
            rings.first_ring = shape->m_firstRing;
            rings.blend = shape->m_peel;
            spec.gathers.push_back( rings );

            // ... and the band fans into the pads of the part it ends on
            if( ends.m_endPart )
            {
                fp::GatherSpec fan;
                fan.id = s.id + ":fan";
                fan.from = s.id;
                fan.to = utf8( ends.m_endPart->GetReference() );
                fan.approach = std::max( 0.0, shape->m_approach );
                spec.gathers.push_back( fan );
            }

            // Peels: the peeled nets leave on the way, one gather per part their pads are on
            std::map<std::string, size_t> peelOf;

            for( const FIELD_PEEL& peel : shape->m_peels )
            {
                for( const wxString& net : peel.m_nets )
                {
                    auto it = ends.m_peelPad.find( net );

                    if( it == ends.m_peelPad.end() )
                        continue;

                    const std::string ref = utf8( it->second->GetParentFootprint()->GetReference() );

                    if( !peelOf.count( ref ) )
                    {
                        fp::GatherSpec g;
                        g.id = s.id + ":peel:" + ref;
                        g.from = s.id;
                        g.to = ref;
                        g.peel = true;
                        g.approach = std::max( 0.0, peel.m_approach );
                        peelOf[ref] = spec.gathers.size();
                        spec.gathers.push_back( g );
                    }

                    spec.gathers[peelOf[ref]].nets.push_back( utf8( net ) );
                }
            }
        }

        spec.shapes.push_back( s );
    }

    // A hub with a banded tail keeps its lanes off its part: its inner zone, unless given, is
    // its part's pads' reach and a via and a clearance beyond
    for( fp::ShapeSpec& s : spec.shapes )
    {
        if( s.type != "hub" || s.inner >= 0 || !aBoard )
            continue;

        bool banded = false;

        for( const fp::GatherSpec& g : spec.gathers )
            banded |= g.from == s.id;

        auto part = hubParts.find( s.id );

        if( !banded || part == hubParts.end() )
            continue;

        const FOOTPRINT* foot = part->second;

        double reach = 0;

        for( const PAD* pad : foot->Pads() )
        {
            const VECTOR2I size = pad->GetSize( PADSTACK::ALL_LAYERS );
            reach = std::max( reach, fp::dist( mmV( pad->GetPosition() ), s.at )
                                             + mm( std::max( size.x, size.y ) ) / 2 );
        }

        const double via = aRules ? aRules->via : 0.45;
        const double clearance = aRules ? aRules->clearance : 0.14;

        s.inner = reach + via + clearance;
    }

    return true;
}


bool FieldMigrate( FIELD_DEF& aDef, const BOARD* aBoard )
{
    if( !aDef.HasOldParts() || !aBoard )
        return false;

    // Snapped points where their parts are now (as the old saves had them follow), once
    for( FIELD_SHAPE& shape : aDef.m_shapes )
    {
        for( const auto& [index, snap] : shape.m_oldSnaps )
        {
            if( index < 0 || index >= (int) shape.m_points.size() )
                continue;

            if( const FOOTPRINT* foot = FieldSnapFootprint( aBoard, snap ) )
                shape.m_points[index] = FieldSnapPoint( foot, snap );
        }
    }

    aDef.Tidy();

    // The signal nets, as the scene finds them (the old rule took signals only)
    std::set<wxString> signals;
    {
        FIELD_DEF bare = aDef;

        for( FIELD_SHAPE& shape : bare.m_shapes )
        {
            shape.m_oldBand = false;
            shape.m_bandNets.clear();
            shape.m_peels.clear();
        }

        FIELD_SCENE scene;
        FieldBuildScene( aBoard, bare, {}, scene );
        signals.insert( scene.m_signals.begin(), scene.m_signals.end() );
    }

    auto partNets = []( const FOOTPRINT* aFoot )
                    {
                        std::set<wxString> nets;

                        for( const PAD* pad : aFoot->Pads() )
                        {
                            if( pad->GetNetCode() > 0 )
                                nets.insert( pad->GetNetname() );
                        }

                        return nets;
                    };

    // The old rule, once: a band's nets were the signal nets its hub's part shares with the
    // part its tail ends on, and a peel's part's nets the hub's part shares (all, or those the
    // peel named)
    for( FIELD_SHAPE& shape : aDef.m_shapes )
    {
        const int        hub = shape.IsTail() ? aDef.Find( shape.m_from ) : -1;
        const auto       endSnap = shape.m_points.size() >= 2
                                           ? shape.m_oldSnaps.find( (int) shape.m_points.size() - 1 )
                                           : shape.m_oldSnaps.end();
        const FOOTPRINT* hubFoot = hub >= 0 && !aDef.m_shapes[hub].m_oldSnaps.empty()
                                           ? FieldSnapFootprint( aBoard,
                                                     aDef.m_shapes[hub].m_oldSnaps.begin()->second )
                                           : nullptr;
        const FOOTPRINT* endFoot = endSnap != shape.m_oldSnaps.end()
                                           ? FieldSnapFootprint( aBoard, endSnap->second )
                                           : nullptr;

        if( shape.m_oldBand && shape.m_bandNets.empty() && hubFoot && endFoot )
        {
            const std::set<wxString> hubNets = partNets( hubFoot );
            std::set<wxString>       seen;

            for( const PAD* pad : endFoot->Pads() )
            {
                const wxString net = pad->GetNetname();

                if( pad->GetNetCode() > 0 && hubNets.count( net ) && signals.count( net )
                    && seen.insert( net ).second )
                {
                    shape.m_bandNets.push_back( net );
                }
            }

            for( FIELD_PEEL& peel : shape.m_peels )
            {
                if( peel.m_oldReference.IsEmpty() && peel.m_oldFootprint == niluuid )
                    continue;

                FIELD_SNAP named;
                named.m_footprint = peel.m_oldFootprint;
                named.m_reference = peel.m_oldReference;

                const FOOTPRINT*         part = FieldSnapFootprint( aBoard, named );
                const std::set<wxString> only( peel.m_nets.begin(), peel.m_nets.end() );

                peel.m_nets.clear();

                if( !part || part == endFoot )
                    continue;

                for( const PAD* pad : part->Pads() )
                {
                    const wxString net = pad->GetNetname();

                    if( pad->GetNetCode() <= 0 || !hubNets.count( net ) || !signals.count( net )
                        || seen.count( net ) || ( !only.empty() && !only.count( net ) ) )
                    {
                        continue;
                    }

                    seen.insert( net );
                    shape.m_bandNets.push_back( net );
                    peel.m_nets.push_back( net );
                }
            }
        }
    }

    // The parts let go
    for( FIELD_SHAPE& shape : aDef.m_shapes )
    {
        shape.m_oldSnaps.clear();
        shape.m_oldBand = false;

        for( FIELD_PEEL& peel : shape.m_peels )
        {
            peel.m_oldFootprint = niluuid;
            peel.m_oldReference.clear();
        }
    }

    aDef.Tidy();
    return true;
}


bool FieldBuildScene( const BOARD* aBoard, const FIELD_DEF& aDef, const std::set<KIID>& aIgnore,
                      FIELD_SCENE& aOut )
{
    aOut = FIELD_SCENE();

    const FIELD_SETTINGS& st = aDef.m_settings;
    fp::Scene&            sc = aOut.m_scene;

    aOut.m_layers = FieldLayers( aBoard, st );

    if( !aOut.m_layers.Ok() )
    {
        aOut.m_why = aOut.m_layers.m_problem;
        return false;
    }

    for( const wxString& note : aOut.m_layers.m_notes )
        aOut.m_notes.push_back( note );

    const PCB_LAYER_ID* L = aOut.m_layers.m_layer;

    for( int k = 0; k < FIELD_ROLES; k++ )
        sc.layer_names[k] = utf8( aBoard->GetLayerName( L[k] ) );

    // The power-plane stack: the plane's layer, and its rail when named or already poured
    if( aOut.m_layers.m_powerStack )
    {
        sc.power_layer = utf8( aBoard->GetLayerName( aOut.m_layers.m_power ) );
        sc.power_net = utf8( aOut.m_layers.m_powerNet );
    }

    aOut.m_notes.push_back( aOut.m_layers.m_stackWhy );

    auto roleOf = [&]( PCB_LAYER_ID aLayer ) -> int
                  {
                      for( int k = 0; k < 3; k++ )
                      {
                          if( L[k] == aLayer )
                              return k;
                      }

                      return -1;
                  };

    // The outline
    for( const BOARD_ITEM* item : aBoard->Drawings() )
    {
        if( item->Type() == PCB_SHAPE_T )
            addOutline( static_cast<const PCB_SHAPE*>( item ), sc.outline );
    }

    for( const FOOTPRINT* foot : aBoard->Footprints() )
    {
        for( const BOARD_ITEM* item : foot->GraphicalItems() )
        {
            if( item->Type() == PCB_SHAPE_T )
                addOutline( static_cast<const PCB_SHAPE*>( item ), sc.outline );
        }
    }

    if( sc.outline.empty() )
    {
        aOut.m_why = _( "the board has no outline on Edge.Cuts" );
        return false;
    }

    // The ground net: the biggest pour on the ground layer, else GND
    {
        double best = 0;

        for( const ZONE* zone : aBoard->Zones() )
        {
            if( zone->GetIsRuleArea() || zone->IsTeardropArea() || zone->GetNetCode() <= 0
                || !zone->IsOnLayer( L[FIELD_GROUND] ) )
            {
                continue;
            }

            const double area = std::fabs( const_cast<ZONE*>( zone )->Outline()->Area() );

            if( area > best )
            {
                best = area;
                aOut.m_ground = zone->GetNetname();
            }
        }

        if( aOut.m_ground.IsEmpty() )
        {
            for( const NETINFO_ITEM* net : aBoard->GetNetInfo() )
            {
                if( net->GetNetname().CmpNoCase( wxS( "GND" ) ) == 0 )
                    aOut.m_ground = net->GetNetname();
            }

            aOut.m_notes.push_back( aOut.m_ground.IsEmpty()
                    ? wxString::Format( _( "no ground pour on %s and no net GND: no ground "
                                           "vias" ), aBoard->GetLayerName( L[FIELD_GROUND] ) )
                    : wxString::Format( _( "no ground pour on %s: Route adds one for %s over "
                                           "the board (its pads get vias to the plane)" ),
                                        aBoard->GetLayerName( L[FIELD_GROUND] ),
                                        aOut.m_ground ) );
        }
    }

    // Pads: the front's surface pads and every plated through pad; holes; surface pads
    // elsewhere are obstacles on their layer
    std::map<wxString, int>       padCount;
    std::vector<wxString>         firstSeen;

    for( const FOOTPRINT* foot : aBoard->Footprints() )
    {
        for( const PAD* pad : foot->Pads() )
        {
            if( pad->GetAttribute() == PAD_ATTRIB::NPTH )
            {
                const VECTOR2I drill = pad->GetDrillSize();

                if( drill.x > 0 )
                {
                    sc.hole_at.push_back( mmV( pad->GetPosition() ) );
                    sc.hole_d.push_back( mm( std::max( drill.x, drill.y ) ) );
                }

                // Copper round a non-plated hole: an obstacle
                if( !( pad->GetLayerSet() & LSET::AllCuMask() ).any() )
                    continue;
            }

            const bool tht = pad->GetAttribute() == PAD_ATTRIB::PTH;

            // A surface pad on the back (B.Cu, the field's lane or hop layer): a terminal there
            // (the core finds its back layer by the name B.Cu)
            const bool back = !tht && pad->GetAttribute() != PAD_ATTRIB::NPTH
                              && !pad->IsOnLayer( L[FIELD_FRONT] ) && pad->IsOnLayer( B_Cu )
                              && ( L[FIELD_LANE] == B_Cu || L[FIELD_HOP] == B_Cu )
                              && aBoard->GetLayerName( B_Cu ) == wxS( "B.Cu" );

            if( !tht && !back && !pad->IsOnLayer( L[FIELD_FRONT] ) )
            {
                for( int role : { FIELD_LANE, FIELD_HOP } )
                {
                    if( pad->IsOnLayer( L[role] ) )
                    {
                        fp::PadIn   q = padIn( pad, L[role], foot );
                        fp::Keepout ko;

                        ko.layers = 1 << role;
                        ko.poly = q.kind == fp::PadIn::POLY
                                          ? q.poly
                                          : rectCorners( pad->ShapePos( L[role] ),
                                                         VECTOR2D( pad->GetSize( L[role] ) ) / 2.0,
                                                         pad->GetOrientation() );
                        sc.keepouts.push_back( ko );
                        aOut.m_backPads++;
                    }
                }

                continue;
            }

            if( pad->GetAttribute() == PAD_ATTRIB::NPTH )
                continue;

            fp::PadIn q = padIn( pad, tht ? ( pad->IsOnLayer( L[FIELD_FRONT] ) ? L[FIELD_FRONT]
                                                                               : F_Cu )
                                          : back ? B_Cu : L[FIELD_FRONT], foot );
            q.back = back;

            if( back )
                aOut.m_backTerminals++;

            // Its own clearance (else its footprint's), kept when larger than the rule (below)
            std::optional<int> own = pad->GetLocalClearance();

            if( !own )
                own = foot->GetLocalClearance();

            if( own && *own > 0 )
                q.clearance = mm( *own );

            sc.pads.push_back( q );

            if( !q.net.empty() && q.net.rfind( "unconnected", 0 ) != 0 )
            {
                wxString net = wxString::FromUTF8( q.net );

                if( padCount[net]++ == 0 )
                    firstSeen.push_back( net );
            }
        }
    }

    if( aOut.m_backPads )
    {
        aOut.m_notes.push_back( wxString::Format( _( "%d surface pads not on %s are obstacles "
                                                     "only" ),
                                                  aOut.m_backPads,
                                                  aBoard->GetLayerName( L[FIELD_FRONT] ) ) );
    }

    if( aOut.m_backTerminals )
    {
        aOut.m_notes.push_back( wxString::Format( _( "%d surface pads on B.Cu are routed there "
                                                     "(the back layer's copper reaches them)" ),
                                                  aOut.m_backTerminals ) );
    }

    // The nets: signals by name, rails as first met, ground
    const BOARD_DESIGN_SETTINGS& bds = aBoard->GetDesignSettings();
    std::shared_ptr<NETCLASS>    dflt = bds.m_NetSettings ? bds.m_NetSettings->GetDefaultNetclass()
                                                          : nullptr;
    const int dfltTrack = dflt && dflt->HasTrackWidth() ? dflt->GetTrackWidth()
                                                        : bds.m_TrackMinWidth;

    const std::vector<wxString> netPatterns = words( st.m_markedNets );
    const std::vector<wxString> classNames = words( st.m_markedClasses );
    std::vector<std::pair<wxString, double>> rails;
    int                                      clearance = std::max( bds.m_MinClearance, 0 );
    std::map<wxString, double>               netClearance;   // mm, per net from its class

    if( dflt && dflt->HasClearance() )
        clearance = std::max( clearance, dflt->GetClearance() );

    // The power plane's rail: named or poured, else (as the planner takes it) the rail with the
    // most pads; settled below once the rails are known
    wxString power = aOut.m_layers.m_powerStack ? aOut.m_layers.m_powerNet : wxString();

    for( const wxString& name : firstSeen )
    {
        if( padCount[name] < 2 )
            continue;

        const NETINFO_ITEM* net = aBoard->FindNet( name );
        const NETCLASS*     nc = net ? net->GetNetClass() : nullptr;

        // Its class's clearance, its own (two nets keep the larger of theirs): only those wider
        // than the rule are passed (settled below, once the rule is known)
        if( nc && nc->HasClearance() && nc->GetClearance() > 0 )
            netClearance[name] = mm( nc->GetClearance() );

        bool marked = false;

        for( const wxString& pattern : netPatterns )
            marked |= WildCompareString( pattern, name, false );

        for( const wxString& cls : classNames )
            marked |= nc && nc->ContainsNetclassWithName( cls );

        if( marked && name != aOut.m_ground )
            aOut.m_marked.push_back( name );

        if( name == aOut.m_ground )
            continue;

        auto custom = st.m_railWidths.find( name );

        if( custom != st.m_railWidths.end() && custom->second > 0 )
        {
            rails.emplace_back( name, custom->second );
        }
        else if( nc && nc->HasTrackWidth() && nc->GetTrackWidth() > dfltTrack )
        {
            rails.emplace_back( name, mm( nc->GetTrackWidth() ) );
        }
        else
        {
            aOut.m_signals.push_back( name );
        }
    }

    std::sort( aOut.m_signals.begin(), aOut.m_signals.end(),
               []( const wxString& a, const wxString& b ) { return utf8( a ) < utf8( b ); } );

    if( aOut.m_layers.m_powerStack )
    {
        wxString why = _( "named" );

        if( power.IsEmpty() )
        {
            // The planner's choice: of the rails in their order, the first with the most pads
            int best = 0;

            for( const auto& [name, width] : rails )
            {
                if( padCount[name] > best )
                {
                    best = padCount[name];
                    power = name;
                }
            }

            why = _( "the rail with the most pads" );
        }
        else if( aOut.m_layers.m_powerNet != st.m_powerNet )
        {
            why = wxString::Format( _( "its zone is on %s" ),
                                    aBoard->GetLayerName( aOut.m_layers.m_power ) );
        }

        if( power == aOut.m_ground )
            power.clear();

        aOut.m_power = power;
        aOut.m_notes.push_back( power.IsEmpty()
                ? wxString::Format( _( "no rail for the power plane on %s: name one (Plane net)" ),
                                    aBoard->GetLayerName( aOut.m_layers.m_power ) )
                : wxString::Format( _( "%s is the power plane's rail (%s): a via to %s from each "
                                       "of its pads, no tracks" ),
                                    power, why, aBoard->GetLayerName( aOut.m_layers.m_power ) ) );
    }

    // The plane's rail goes to the planner as it is (the planner plans it as the ground), but
    // is not one of the connections counted: its pads are counted on its plane
    for( const wxString& name : aOut.m_signals )
    {
        fp::NetIn n;
        n.name = utf8( name );
        n.cls = fp::NetIn::SIGNAL;
        sc.nets.push_back( n );

        if( name != aOut.m_power )
            aOut.m_signalOf += padCount[name] - 1;
    }

    for( const auto& [name, width] : rails )
    {
        fp::NetIn n;
        n.name = utf8( name );
        n.cls = fp::NetIn::RAIL;
        n.width = width;
        sc.nets.push_back( n );

        if( name == aOut.m_power )
            continue;

        aOut.m_rails.push_back( name );
        aOut.m_railOf += padCount[name] - 1;
    }

    aOut.m_signals.erase( std::remove( aOut.m_signals.begin(), aOut.m_signals.end(), aOut.m_power ),
                          aOut.m_signals.end() );

    if( !aOut.m_ground.IsEmpty() )
    {
        fp::NetIn n;
        n.name = utf8( aOut.m_ground );
        n.cls = fp::NetIn::GROUND;
        sc.nets.push_back( n );
    }

    for( const wxString& name : aOut.m_marked )
        sc.marked.push_back( utf8( name ) );

    // The power stack's rails pinned either way (the planner's planning phase: a region of the
    // power layer, or tracks); only a rail can be either, a name that is none is said
    if( aOut.m_layers.m_powerStack )
    {
        auto pin = [&]( const wxString& aText, std::vector<std::string>& aTo, const wxString& aWhat )
                   {
                       for( const wxString& name : words( aText ) )
                       {
                           const bool rail = std::any_of( rails.begin(), rails.end(),
                                                          [&]( const auto& r )
                                                          {
                                                              return r.first == name;
                                                          } );

                           if( rail && name != aOut.m_power )
                               aTo.push_back( utf8( name ) );
                           else
                               aOut.m_notes.push_back( wxString::Format( _( "%s (%s): not a rail "
                                                                            "of the field's, left "
                                                                            "as it is" ),
                                                                         name, aWhat ) );
                       }
                   };

        pin( st.m_planeNets, sc.plane_nets, _( "Plane nets" ) );
        pin( st.m_trackNets, sc.track_nets, _( "Track nets" ) );
    }

    // The rules
    fp::Rules& r = sc.rules;

    r.track = st.m_track > 0 ? st.m_track : mm( std::max( dfltTrack, bds.m_TrackMinWidth ) );
    r.clearance = st.m_clearance > 0 ? st.m_clearance : mm( clearance );

    if( st.m_pitch > r.track + r.clearance )
        r.clearance = st.m_pitch - r.track;

    int via = dflt && dflt->HasViaDiameter() ? dflt->GetViaDiameter() : bds.m_ViasMinSize;
    int drill = dflt && dflt->GetViaDrillOpt() ? dflt->GetViaDrill() : bds.m_MinThroughDrill;

    drill = std::max( drill, bds.m_MinThroughDrill );
    via = std::max( { via, bds.m_ViasMinSize, drill + 2 * bds.m_ViasMinAnnularWidth } );

    r.via = st.m_via > 0 ? st.m_via : mm( via );
    r.drill = st.m_drill > 0 ? st.m_drill : mm( drill );
    r.edge = bds.m_CopperEdgeClearance > 0 ? mm( bds.m_CopperEdgeClearance ) : r.clearance;
    r.hole_clearance = bds.m_HoleClearance > 0 ? mm( bds.m_HoleClearance ) : r.clearance;

    // Custom rules (.kicad_dru) may ask more from the edge or a hole: their worst is taken
    if( bds.m_DRCEngine )
    {
        DRC_CONSTRAINT worst;

        if( bds.m_DRCEngine->QueryWorstConstraint( EDGE_CLEARANCE_CONSTRAINT, worst ) )
            r.edge = std::max( r.edge, mm( worst.GetValue().Min() ) );

        if( bds.m_DRCEngine->QueryWorstConstraint( HOLE_CLEARANCE_CONSTRAINT, worst ) )
            r.hole_clearance = std::max( r.hole_clearance, mm( worst.GetValue().Min() ) );
    }

    // Each net's class clearance, when larger than the rule (the planner keeps the larger of two
    // nets' clearances between their copper)
    std::set<std::string> listed;

    for( fp::NetIn& n : sc.nets )
    {
        auto it = netClearance.find( wxString::FromUTF8( n.name ) );

        n.clearance = it != netClearance.end() && it->second > r.clearance + 1e-9 ? it->second
                                                                                  : 0.0;
        listed.insert( n.name );
    }

    // A pad's own clearance only when it asks more than the rule.  A pad whose net is not one
    // the planner routes (a single pad) keeps its class's clearance as its own.
    for( fp::PadIn& q : sc.pads )
    {
        if( !q.net.empty() && !listed.count( q.net ) )
        {
            const NETINFO_ITEM* net = aBoard->FindNet( wxString::FromUTF8( q.net ) );
            const NETCLASS*     nc = net ? net->GetNetClass() : nullptr;

            if( nc && nc->HasClearance() )
                q.clearance = std::max( q.clearance, mm( nc->GetClearance() ) );
        }

        if( q.clearance <= r.clearance + 1e-9 )
            q.clearance = 0;
    }

    // Rule areas that keep tracks or vias out
    auto addKeepout = [&]( const ZONE* aZone )
                      {
                          if( !aZone->GetIsRuleArea()
                              || !( aZone->GetDoNotAllowTracks() || aZone->GetDoNotAllowVias() ) )
                          {
                              return;
                          }

                          int bits = 0;

                          for( int k = 0; k < 3; k++ )
                          {
                              if( aZone->IsOnLayer( L[k] ) )
                                  bits |= 1 << k;
                          }

                          // A via crosses every layer: kept out of the area on all of them
                          if( bits && aZone->GetDoNotAllowVias() )
                              bits = 7;

                          if( !bits )
                              return;

                          for( int o = 0; o < aZone->Outline()->OutlineCount(); o++ )
                          {
                              fp::Keepout ko;
                              ko.layers = bits;
                              ko.poly = outlineMm( *aZone->Outline(), o );

                              if( ko.poly.size() >= 3 )
                                  sc.keepouts.push_back( ko );
                          }
                      };

    for( const ZONE* zone : aBoard->Zones() )
        addKeepout( zone );

    for( const FOOTPRINT* foot : aBoard->Footprints() )
    {
        for( const ZONE* zone : foot->Zones() )
            addKeepout( zone );
    }

    // Copper already there (but the field's own): obstacles.  Pours are refilled round the
    // field, so they are not.
    for( const PCB_TRACK* track : aBoard->Tracks() )
    {
        if( aIgnore.count( track->m_Uuid ) )
            continue;

        fp::CopperIn cu;
        cu.net = track->GetNetCode() > 0 ? utf8( track->GetNetname() ) : std::string();

        if( track->Type() == PCB_VIA_T )
        {
            const PCB_VIA* v = static_cast<const PCB_VIA*>( track );

            cu.via = true;
            cu.at = mmV( v->GetPosition() );
            cu.size = mm( v->GetWidth( F_Cu ) );
            cu.layers = 7;
        }
        else
        {
            const int role = roleOf( track->GetLayer() );

            if( role < 0 )
                continue;

            cu.layers = 1 << role;
            cu.width = mm( track->GetWidth() );

            if( track->Type() == PCB_ARC_T )
            {
                const PCB_ARC* a = static_cast<const PCB_ARC*>( track );
                cu.path.p.push_back( arc3( mmV( a->GetStart() ), mmV( a->GetMid() ),
                                           mmV( a->GetEnd() ) ) );
            }
            else
            {
                cu.path.p.push_back( fp::Prim::line( mmV( track->GetStart() ),
                                                     mmV( track->GetEnd() ) ) );
            }
        }

        sc.copper.push_back( cu );
    }

    // The parts, for the planner's moves: each footprint's courtyard (the box of its side's
    // CrtYd, board coordinates; none: the core takes its pads' box) and whether it must stay
    // (locked, or holding a hole: a through pad or a non-plated hole)
    for( const FOOTPRINT* foot : aBoard->Footprints() )
    {
        const wxString ref = foot->GetReference();

        if( ref.IsEmpty() )
            continue;

        fp::PartIn   part;
        BOX2I        own, any;
        const PCB_LAYER_ID side = foot->IsFlipped() ? B_CrtYd : F_CrtYd;

        part.ref = utf8( ref );

        for( const BOARD_ITEM* item : foot->GraphicalItems() )
        {
            if( item->GetLayer() != F_CrtYd && item->GetLayer() != B_CrtYd )
                continue;

            const BOX2I b = item->GetBoundingBox();

            any.Merge( b );

            if( item->GetLayer() == side )
                own.Merge( b );
        }

        const BOX2I& box = own.GetWidth() > 0 || own.GetHeight() > 0 ? own : any;

        if( box.GetWidth() > 0 && box.GetHeight() > 0 )
        {
            const fp::V a = mmV( box.GetOrigin() );
            const fp::V b = mmV( box.GetEnd() );

            part.courtyard = { fp::V( a.x, a.y ), fp::V( b.x, a.y ), fp::V( b.x, b.y ),
                               fp::V( a.x, b.y ) };
        }

        bool fixed = foot->IsLocked();

        for( const PAD* pad : foot->Pads() )
            fixed |= pad->GetAttribute() == PAD_ATTRIB::PTH || pad->GetAttribute() == PAD_ATTRIB::NPTH;

        if( fixed )
            part.fixed = 1;

        // A part on the back: its body is kept clear on the back layer when asked
        // (Options::keep_back_clear)
        part.back = foot->IsFlipped();

        sc.parts.push_back( part );
    }

    // The options (the core's defaults, as its own cases run)
    sc.opt.radius = std::max( 0.05, st.m_minRadius );
    sc.opt.rounds = std::max( 1, st.m_rounds );
    sc.opt.moves = st.m_moveParts;
    sc.opt.budget_s = std::max( 0.0, st.m_budget );
    sc.opt.keep_back_clear = st.m_keepBackClear;

    // The power layer's pours: how far a region grows (below 0: fill), its neck, the zones' least
    // width (the core's self-check fills with it, as the zones made from the plan will)
    sc.opt.plane_grow = st.m_planeGrow;
    sc.opt.plane_neck = std::max( 0.05, st.m_planeNeck );
    sc.opt.plane_min_width = std::max( 0.05, st.m_planeMinWidth );
    // the background's own corridors, the least bridge, slivers given to regions, bays closed
    sc.opt.plane_background_width = std::max( 0.05, st.m_planeBackgroundWidth );
    sc.opt.plane_bridge = std::max( 0.05, st.m_planeBridge );
    sc.opt.plane_sliver = std::max( 0.0, st.m_planeSliver );
    sc.opt.plane_close = std::max( 0.0, st.m_planeClose );
    // via antipads kept out of KiCad's neck band by the router (0: off; the planner plugs)
    sc.opt.plane_antipad_gap = std::max( 0.0, st.m_planeAntipadGap );
    // The board's minimum connection width (its DRC's connection_width check): a plane neck under
    // it is a problem (KiCad warns), one from it up to the zones' least width is thin (a note)
    sc.opt.min_connection_width =
            std::max( 0.0, pcbIUScale.IUTomm( aBoard->GetDesignSettings().m_MinConn ) );

    aOut.m_key = sceneKey( sc );

    if( aOut.m_signals.empty() && aOut.m_rails.empty() )
    {
        aOut.m_why = _( "no net has two pads to join" );
        return false;
    }

    wxString why;

    if( !FieldShapes( aDef, aOut.m_shapes, &why, aBoard, &aOut ) )
    {
        aOut.m_why = why;
        return false;
    }

    if( aOut.m_shapes.m_field )
        sc.field = aOut.m_shapes.m_spec;
    else
        sc.chart = aOut.m_shapes.m_chart;

    return true;
}


// ---- The plan to the board ----


namespace
{

struct PIECE
{
    bool  arc = false;
    fp::V a, m, b;
    double r = 0;
};


/// The plan's path as lines and arcs: pieces under a micron dropped (their ends joined), arcs
/// with almost no chord written as lines.
std::vector<PIECE> pieces( const fp::Path& aPath )
{
    std::vector<PIECE> out;

    for( const fp::Prim& q : aPath.p )
    {
        PIECE p;
        p.arc = q.arc;
        p.a = q.a;
        p.b = q.b;

        if( q.arc )
        {
            p.m = q.at( 0.5 );
            p.r = q.r;

            if( fp::dist( q.a, q.b ) < 2e-3 )
                p.arc = false;
        }

        if( !p.arc && fp::dist( p.a, p.b ) < 1e-3 )
        {
            if( !out.empty() )
                out.back().b = p.b;

            continue;
        }

        if( !out.empty() && !( out.back().b == p.a ) )
        {
            if( !p.arc )
                p.a = out.back().b;
            else
                out.back().b = p.a;
        }

        out.push_back( p );
    }

    return out;
}

} // namespace


std::vector<BOARD_ITEM*> FieldMakeCopper( const fp::Plan& aPlan, const FIELD_SCENE& aScene,
                                          BOARD* aBoard )
{
    std::vector<BOARD_ITEM*> out;
    const PCB_LAYER_ID*      L = aScene.m_layers.m_layer;
    const int                via = iu( aScene.m_scene.rules.via );
    const int                drill = iu( aScene.m_scene.rules.drill );

    // A flat arc ending on a pad is written as two lines (KiCad lost the pad connection of a
    // 35 mm arc, as the core's emitter found)
    auto onPad = [&]( const VECTOR2I& aP, PCB_LAYER_ID aLayer )
                 {
                     for( const FOOTPRINT* foot : aBoard->Footprints() )
                     {
                         if( !foot->GetBoundingBox().Contains( aP ) )
                             continue;

                         for( const PAD* pad : foot->Pads() )
                         {
                             if( pad->IsOnLayer( aLayer ) && pad->HitTest( aP, 0 ) )
                                 return true;
                         }
                     }

                     return false;
                 };

    for( const fp::NetPlan& np : aPlan.nets )
    {
        NETINFO_ITEM* net = aBoard->FindNet( wxString::FromUTF8( np.name ) );

        if( !net )
            continue;

        for( const fp::Track& t : np.tracks )
        {
            if( t.layer < 0 || t.layer > 2 )
                continue;

            const PCB_LAYER_ID layer = L[t.layer];
            const int          width = iu( t.width );

            for( const PIECE& p : pieces( t.path ) )
            {
                const VECTOR2I a = iuV( p.a ), b = iuV( p.b );

                auto line = [&]( const VECTOR2I& s, const VECTOR2I& e )
                            {
                                if( s == e )
                                    return;

                                PCB_TRACK* tr = new PCB_TRACK( aBoard );
                                tr->SetStart( s );
                                tr->SetEnd( e );
                                tr->SetWidth( width );
                                tr->SetLayer( layer );
                                tr->SetNet( net );
                                out.push_back( tr );
                            };

                if( !p.arc )
                {
                    line( a, b );
                    continue;
                }

                // As the core's own emitter writes arcs (emit_plan.py): flatter than 0.2 um a
                // line; a flat arc ending on a pad two lines; an arc ending on a pad or a via
                // its last 50 um there a line (KiCad can lose the connection of an arc's end
                // on a pad or a via, seen at 1.8, 7 and 35 mm radius)
                const double chord = fp::dist( p.a, p.b );
                fp::V        centre;
                double       radius = 0;

                {
                    const fp::Prim c = arc3( p.a, p.m, p.b );

                    if( c.arc )
                    {
                        centre = c.c;
                        radius = c.r;
                    }
                }

                if( radius <= 0 || chord < 2e-3 || chord * chord / ( 8 * radius ) < 2e-4 )
                {
                    line( a, b );
                    continue;
                }

                const bool padA = onPad( a, layer ), padB = onPad( b, layer );

                if( radius > 20.0 && ( padA || padB ) )
                {
                    // Fine chords (sag under 0.5 um): two chords ran 94 um inside a 0.75 mm
                    // rail's arc and put a via 80 um too near (the core's emitter, 07d823d)
                    auto angOf = [&]( const fp::V& q )
                                 {
                                     return std::atan2( q.y - centre.y, q.x - centre.x );
                                 };
                    auto ccwOf = [&]( double x, double y )
                                 {
                                     double d = std::fmod( y - x, 2 * M_PI );
                                     return d < 0 ? d + 2 * M_PI : d;
                                 };

                    const double f0 = angOf( p.a ), fm = angOf( p.m ), f1 = angOf( p.b );
                    const double fsw = ccwOf( f0, fm ) <= ccwOf( f0, f1 ) ? ccwOf( f0, f1 )
                                                                          : -ccwOf( f1, f0 );
                    const double step = 2 * std::acos( 1.0 - 0.0005 / radius );
                    const int    n = std::max( 2, (int) std::ceil( std::fabs( fsw ) / step ) );
                    VECTOR2I     prev = a;

                    for( int i = 1; i <= n; i++ )
                    {
                        const double   t = f0 + fsw * i / n;
                        const VECTOR2I q = i == n ? b
                                                  : iuV( fp::V{ centre.x + radius * std::cos( t ),
                                                                centre.y + radius * std::sin( t ) } );
                        line( prev, q );
                        prev = q;
                    }

                    continue;
                }

                auto onVia = [&]( const fp::V& aP )
                             {
                                 for( const fp::Via& v : np.vias )
                                 {
                                     if( std::fabs( v.at.x - aP.x ) < 1e-4
                                         && std::fabs( v.at.y - aP.y ) < 1e-4 )
                                     {
                                         return true;
                                     }
                                 }

                                 return false;
                             };

                const bool endA = padA || onVia( p.a ), endB = padB || onVia( p.b );

                auto arc = [&]( const fp::V& aS, const fp::V& aM, const fp::V& aE )
                           {
                               const VECTOR2I s = iuV( aS ), m = iuV( aM ), e = iuV( aE );

                               // Too flat to keep its middle off the chord in whole nanometres
                               if( s == e || m == s || m == e )
                               {
                                   line( s, e );
                                   return;
                               }

                               PCB_ARC* pa = new PCB_ARC( aBoard );
                               pa->SetStart( s );
                               pa->SetMid( m );
                               pa->SetEnd( e );
                               pa->SetWidth( width );
                               pa->SetLayer( layer );
                               pa->SetNet( net );
                               out.push_back( pa );
                           };

                if( !endA && !endB )
                {
                    arc( p.a, p.m, p.b );
                    continue;
                }

                // The 50 um at a pad's or a via's end a line
                const double cut = 0.05;
                auto ang = [&]( const fp::V& q ) { return std::atan2( q.y - centre.y, q.x - centre.x ); };
                auto ccw = [&]( double x, double y )
                           {
                               double d = std::fmod( y - x, 2 * M_PI );
                               return d < 0 ? d + 2 * M_PI : d;
                           };

                const double a0 = ang( p.a ), am = ang( p.m ), a1 = ang( p.b );
                const double sw = ccw( a0, am ) <= ccw( a0, a1 ) ? ccw( a0, a1 )
                                                                  : -ccw( a1, a0 );
                const double d = cut / radius;

                if( std::fabs( sw ) <= d * ( (int) endA + (int) endB ) * 1.5 )
                {
                    line( a, b );
                    continue;
                }

                auto P = [&]( double th )
                         {
                             return fp::V( centre.x + radius * std::cos( th ),
                                           centre.y + radius * std::sin( th ) );
                         };

                const double s0 = a0 + ( endA ? std::copysign( d, sw ) : 0 );
                const double s1 = a0 + sw - ( endB ? std::copysign( d, sw ) : 0 );
                const fp::V  A = endA ? P( s0 ) : p.a;
                const fp::V  B = endB ? P( s1 ) : p.b;

                if( endA )
                    line( a, iuV( A ) );

                arc( A, P( ( s0 + s1 ) / 2 ), B );

                if( endB )
                    line( iuV( B ), b );
            }
        }

        for( const fp::Via& v : np.vias )
        {
            PCB_VIA* pv = new PCB_VIA( aBoard );
            pv->SetPosition( iuV( v.at ) );
            pv->SetViaType( VIATYPE::THROUGH );
            pv->SetLayerPair( F_Cu, B_Cu );
            pv->SetWidth( via );
            pv->SetDrill( drill );
            pv->SetNet( net );
            out.push_back( pv );
        }
    }

    return out;
}


/**
 * A zone of the power layer as the core's self-check filled it: its least width the plan's
 * (PlaneOut::min_width), the clearance the planner kept (the board's, else aClearance mm),
 * pads joined solid (a region is narrow round its pads, too narrow for thermal spokes; vias of
 * the zone's net always join a solid fill), islands removed.
 */
static void fieldPourAsChecked( ZONE* aZone, const fp::PlaneOut& aPlane, const BOARD* aBoard,
                                double aClearance )
{
    const BOARD_DESIGN_SETTINGS& bds = aBoard->GetDesignSettings();
    int                          clearance = bds.m_MinClearance;

    if( aClearance > 0 )
        clearance = pcbIUScale.mmToIU( aClearance );
    else if( bds.m_NetSettings && bds.m_NetSettings->GetDefaultNetclass() )
        clearance = std::max( clearance, bds.m_NetSettings->GetDefaultNetclass()->GetClearance() );

    const double minWidth = aPlane.min_width > 0 ? aPlane.min_width : 0.2;

    aZone->SetLocalClearance( std::max( clearance, (int) pcbIUScale.mmToIU( 0.05 ) ) );
    aZone->SetMinThickness( pcbIUScale.mmToIU( minWidth ) );
    aZone->SetIslandRemovalMode( ISLAND_REMOVAL_MODE::ALWAYS );
    aZone->SetPadConnection( ZONE_CONNECTION::FULL );
}


/**
 * A zone's outline: aOuter less the union of aHoles.  The core's holes may overlap one another
 * (plugs between three antipads close together, a plug over a region's hole) or cross the
 * outline; KiCad fills a zone whose holes overlap wrongly (copper where three overlap, a
 * clearance error against the next zone), so the holes are merged and cut from the outline, as
 * the core's self-check pours them.
 */
static void fieldZoneOutline( ZONE* aZone, const std::vector<VECTOR2I>& aOuter,
                              const std::vector<std::vector<fp::V>>& aHoles )
{
    SHAPE_POLY_SET poly;
    poly.NewOutline();

    for( const VECTOR2I& p : aOuter )
        poly.Append( p );

    SHAPE_POLY_SET cut;

    for( const std::vector<fp::V>& hole : aHoles )
    {
        if( hole.size() < 3 )
            continue;

        cut.NewOutline();

        for( const fp::V& q : hole )
            cut.Append( iuV( q ) );
    }

    if( cut.OutlineCount() > 0 )
    {
        cut.Simplify();
        poly.Simplify();
        poly.BooleanSubtract( cut );
    }

    *aZone->Outline() = poly;
}


std::vector<ZONE*> FieldPlaneZones( const fp::Plan& aPlan, const BOARD* aBoard,
                                    double aClearance )
{
    std::vector<ZONE*> out;
    const BOX2I        box = aBoard->GetBoardEdgesBoundingBox();

    if( box.GetWidth() <= 0 || box.GetHeight() <= 0 )
        return out;

    for( const fp::PlaneOut& pl : aPlan.planes )
    {
        // A region of the power layer is the field's own (FieldRegionZones)
        if( !pl.outline.empty() )
            continue;

        const wxString     netName = wxString::FromUTF8( pl.net );
        const PCB_LAYER_ID layer = aBoard->GetLayerID( wxString::FromUTF8( pl.layer ) );
        NETINFO_ITEM*      net = aBoard->FindNet( netName );

        if( !net || layer == UNDEFINED_LAYER || !IsCopperLayer( layer ) )
            continue;

        bool poured = false;

        for( const ZONE* zone : aBoard->Zones() )
        {
            poured |= !zone->GetIsRuleArea() && !zone->IsTeardropArea() && zone->IsOnLayer( layer )
                      && zone->GetNetCode() == net->GetNetCode();
        }

        for( const ZONE* zone : out )
            poured |= zone->IsOnLayer( layer ) && zone->GetNetCode() == net->GetNetCode();

        if( poured )
            continue;

        // As the playground boards' ground zone: thermal pads, 0.2 mm min width, 0.3 mm
        // thermal gap and spokes, islands removed, the board's box (the fill keeps the edge
        // clearance)
        ZONE* zone = new ZONE( const_cast<BOARD*>( aBoard ) );

        zone->SetLayer( layer );
        zone->SetNet( net );
        zone->SetZoneName( netName + wxS( " plane" ) );
        zone->SetLocalClearance( pcbIUScale.mmToIU( 0.2 ) );
        zone->SetMinThickness( pcbIUScale.mmToIU( 0.2 ) );
        zone->SetThermalReliefGap( pcbIUScale.mmToIU( 0.3 ) );
        zone->SetThermalReliefSpokeWidth( pcbIUScale.mmToIU( 0.3 ) );
        zone->SetPadConnection( ZONE_CONNECTION::THERMAL );
        zone->SetIslandRemovalMode( ISLAND_REMOVAL_MODE::ALWAYS );

        // The power layer's background, self-checked by the planner: filled as it was checked
        if( pl.pieces > 0 )
            fieldPourAsChecked( zone, pl, aBoard, aClearance );

        // The board's box, less the background's plugs (the core's holes[0]: bars between
        // antipads closer than the least width, and across a strip that narrow at its edge):
        // holes of the whole-layer zone, so no neck is poured there
        fieldZoneOutline( zone,
                          { box.GetOrigin(), VECTOR2I( box.GetRight(), box.GetTop() ),
                            box.GetEnd(), VECTOR2I( box.GetLeft(), box.GetBottom() ) },
                          pl.holes.empty() ? std::vector<std::vector<fp::V>>() : pl.holes[0] );

        zone->SetBorderDisplayStyle( ZONE_BORDER_DISPLAY_STYLE::DIAGONAL_EDGE,
                                     pcbIUScale.mmToIU( 0.5 ), true );
        out.push_back( zone );
    }

    return out;
}


std::vector<ZONE*> FieldRegionZones( const fp::Plan& aPlan, const BOARD* aBoard,
                                     const std::set<KIID>& aOwn, double aClearance )
{
    std::vector<ZONE*>           out;

    auto pour = []( const ZONE* aZone )
                {
                    return !aZone->GetIsRuleArea() && !aZone->IsTeardropArea();
                };

    // Above every zone of a layer's background (the plane without an outline there) that is not
    // the field's own, however it was set: the plan's priorities (1..n, distinct, the smaller
    // region higher) shifted past the highest of them, so they stay distinct
    std::map<std::string, unsigned> base;

    for( const fp::PlaneOut& bg : aPlan.planes )
    {
        if( !bg.outline.empty() )
            continue;

        const PCB_LAYER_ID layer = aBoard->GetLayerID( wxString::FromUTF8( bg.layer ) );

        for( const ZONE* zone : aBoard->Zones() )
        {
            if( pour( zone ) && layer != UNDEFINED_LAYER && zone->IsOnLayer( layer )
                && !aOwn.count( zone->m_Uuid ) && zone->GetNetname() == wxString::FromUTF8( bg.net ) )
            {
                base[bg.layer] = std::max( base[bg.layer], zone->GetAssignedPriority() );
            }
        }
    }

    for( const fp::PlaneOut& pl : aPlan.planes )
    {
        if( pl.outline.empty() )
            continue;

        const PCB_LAYER_ID layer = aBoard->GetLayerID( wxString::FromUTF8( pl.layer ) );
        NETINFO_ITEM*      net = aBoard->FindNet( wxString::FromUTF8( pl.net ) );

        if( !net || layer == UNDEFINED_LAYER || !IsCopperLayer( layer ) )
            continue;

        // The rail poured there already by the person: used as it is
        bool poured = false;

        for( const ZONE* zone : aBoard->Zones() )
        {
            poured |= pour( zone ) && zone->IsOnLayer( layer ) && !aOwn.count( zone->m_Uuid )
                      && zone->GetNetCode() == net->GetNetCode();
        }

        if( poured )
            continue;

        const unsigned priority = base[pl.layer] + (unsigned) std::max( 1, pl.priority );

        for( size_t k = 0; k < pl.outline.size(); k++ )
        {
            const std::vector<fp::V>& loop = pl.outline[k];

            if( loop.size() < 3 )
                continue;

            ZONE* zone = new ZONE( const_cast<BOARD*>( aBoard ) );

            zone->SetLayer( layer );
            zone->SetNet( net );
            zone->SetZoneName( wxString::FromUTF8( pl.net ) + wxS( " region" ) );
            zone->SetAssignedPriority( priority );
            fieldPourAsChecked( zone, pl, aBoard, aClearance );

            // Its holes (the core's holes[k], parallel to the outlines, plugs among them): not
            // poured, so the background they hold stays the background's.  Merged and cut from
            // the outline (one zone per outline; a plug across its edge may cut it in two).
            std::vector<VECTOR2I> outer;

            for( const fp::V& q : loop )
                outer.push_back( iuV( q ) );

            fieldZoneOutline( zone, outer,
                              k < pl.holes.size() ? pl.holes[k]
                                                  : std::vector<std::vector<fp::V>>() );

            zone->SetBorderDisplayStyle( ZONE_BORDER_DISPLAY_STYLE::DIAGONAL_EDGE,
                                         pcbIUScale.mmToIU( 0.5 ), true );
            out.push_back( zone );
        }
    }

    return out;
}


// ---- Meters ----


FIELD_SCENE FieldMovedScene( const FIELD_SCENE& aScene, const std::vector<fp::Move>& aMoves )
{
    FIELD_SCENE out = aScene;

    for( const fp::Move& mv : aMoves )
    {
        const fp::V  d( mv.dx, mv.dy );
        const double t = mv.rotate * M_PI / 180.0;
        const double c = std::cos( t );
        const double sn = std::sin( t );

        // About the footprint's origin (moved), as KiCad turns a footprint: y down, positive
        // anticlockwise on screen
        auto turn = [&]( fp::V& aP, const fp::V& aO )
                    {
                        if( mv.rotate == 0 )
                            return;

                        const double x = aP.x - aO.x;
                        const double y = aP.y - aO.y;
                        aP = fp::V( aO.x + x * c + y * sn, aO.y - x * sn + y * c );
                    };

        std::optional<fp::V> origin;

        for( fp::PadIn& p : out.m_scene.pads )
        {
            if( p.ref != mv.ref )
                continue;

            p.x += d.x;
            p.y += d.y;
            p.fx += d.x;
            p.fy += d.y;
            p.a = p.a + d;
            p.b = p.b + d;

            for( fp::V& q : p.poly )
                q = q + d;

            const fp::V o( p.fx, p.fy );
            fp::V       at( p.x, p.y );

            origin = o;
            turn( at, o );
            turn( p.a, o );
            turn( p.b, o );

            for( fp::V& q : p.poly )
                turn( q, o );

            p.x = at.x;
            p.y = at.y;

            if( std::fmod( std::fabs( mv.rotate ), 180.0 ) == 90.0 )
                std::swap( p.w, p.h );
        }

        for( fp::PartIn& part : out.m_scene.parts )
        {
            if( part.ref != mv.ref )
                continue;

            for( fp::V& q : part.courtyard )
            {
                q = q + d;

                if( origin )
                    turn( q, *origin );
            }
        }
    }

    out.m_key = sceneKey( out.m_scene );
    return out;
}


wxString FieldMoveWords( const fp::Move& aMove )
{
    auto along = []( double aMm, const wxString& aPlus, const wxString& aMinus )
                 {
                     return wxString::Format( wxS( "%s mm %s" ),
                                              wxString::FromCDouble( std::round( std::fabs( aMm ) * 100 ) / 100 ),
                                              aMm > 0 ? aPlus : aMinus );
                 };

    std::vector<wxString> parts;

    if( std::fabs( aMove.dx ) >= 0.0005 )
        parts.push_back( along( aMove.dx, _( "right" ), _( "left" ) ) );

    if( std::fabs( aMove.dy ) >= 0.0005 )
        parts.push_back( along( aMove.dy, _( "down" ), _( "up" ) ) );

    if( std::fabs( aMove.rotate ) >= 0.0005 )
    {
        parts.push_back( wxString::Format( _( "turned %s degrees" ),
                                           wxString::FromCDouble( aMove.rotate ) ) );
    }

    wxString how;

    for( size_t k = 0; k < parts.size(); k++ )
        how += ( k == 0 ? wxString() : wxString( _( " and " ) ) ) + parts[k];

    if( how.IsEmpty() )
        how = _( "in place" );

    // The core's reason ends by saying the net was left out where the part was: the line says
    // only what the move lands
    std::string reason = aMove.reason;
    const size_t cut = reason.find( " (" );

    if( cut != std::string::npos )
        reason = reason.substr( 0, cut );

    return wxString::Format( _( "%s moved %s: %s" ), wxString::FromUTF8( aMove.ref ), how,
                             wxString::FromUTF8( reason ) );
}


FIELD_METERS FieldMeters( const fp::Plan& aPlan, const FIELD_SCENE& aScene, const BOARD* aBoard,
                          const FIELD_SHAPES* aShapes )
{
    FIELD_METERS m;

    // The parts the plan moves: where each was and goes (its courtyard, else its pads)
    for( const fp::Move& mv : aPlan.moves )
    {
        FIELD_METERS::MOVED moved;
        BOX2I               to;

        moved.m_ref = wxString::FromUTF8( mv.ref );
        moved.m_words = FieldMoveWords( mv );

        for( const fp::PartIn& part : aScene.m_scene.parts )
        {
            if( part.ref == mv.ref )
            {
                for( const fp::V& q : part.courtyard )
                    to.Merge( VECTOR2I( pcbIUScale.mmToIU( q.x ), pcbIUScale.mmToIU( q.y ) ) );
            }
        }

        if( !to.IsValid() || ( to.GetWidth() == 0 && to.GetHeight() == 0 ) )
        {
            for( const fp::PadIn& p : aScene.m_scene.pads )
            {
                if( p.ref == mv.ref )
                {
                    const int h = pcbIUScale.mmToIU( std::max( p.w, p.h ) / 2 );
                    const VECTOR2I c( pcbIUScale.mmToIU( p.x ), pcbIUScale.mmToIU( p.y ) );
                    to.Merge( BOX2I( c - VECTOR2I( h, h ), VECTOR2I( 2 * h, 2 * h ) ) );
                }
            }
        }

        moved.m_to = to;
        moved.m_from = to;
        moved.m_from.Move( -VECTOR2I( pcbIUScale.mmToIU( mv.dx ), pcbIUScale.mmToIU( mv.dy ) ) );
        m.m_moves.push_back( moved );
    }

    m.m_connections = aPlan.done + aPlan.joined;
    m.m_signalOf = aScene.m_signalOf;
    m.m_railOf = aScene.m_railOf;
    m.m_needed = aScene.m_signalOf + aScene.m_railOf;
    m.m_lanesUsed = aPlan.lanes_busiest_cut;
    m.m_lanesRoom = aPlan.lanes_room_there;
    m.m_hopsUsed = aPlan.hops_busiest_cut;
    m.m_hopsRoom = aPlan.hops_room_there;

    for( const auto& [phase, secs] : aPlan.timing )
    {
        if( phase == "total" )
            m.m_seconds = secs;
    }

    for( const fp::NetPlan& np : aPlan.nets )
    {
        m.m_tracks += (int) np.tracks.size();
        m.m_vias += (int) np.vias.size();
    }

    auto padsBox = [&]( const wxString& aNet, const wxString& aRef, const wxString& aPad )
                   {
                       BOX2I box;
                       bool  first = true;

                       for( const FOOTPRINT* foot : aBoard->Footprints() )
                       {
                           if( !aRef.IsEmpty() && foot->GetReference() != aRef )
                               continue;

                           for( const PAD* pad : foot->Pads() )
                           {
                               if( pad->GetNetname() != aNet )
                                   continue;

                               if( !aPad.IsEmpty() && pad->GetNumber() != aPad )
                                   continue;

                               if( first )
                                   box = pad->GetBoundingBox();
                               else
                                   box.Merge( pad->GetBoundingBox() );

                               first = false;
                           }
                       }

                       return box;
                   };

    for( const fp::LeftOut& lo : aPlan.left_out )
    {
        FIELD_METERS::LEFT left;
        left.m_net = wxString::FromUTF8( lo.net );
        left.m_reason = wxString::FromUTF8( lo.reason );
        left.m_ref = wxString::FromUTF8( lo.ref );
        left.m_pad = wxString::FromUTF8( lo.pad );
        left.m_missing = lo.missing;
        left.m_box = padsBox( left.m_net, left.m_ref, left.m_pad );

        if( left.m_ref.IsEmpty() )
            m.m_leftOut.push_back( left );
        else
            m.m_stuckPads.push_back( left );
    }

    // The core's problems: where they are, a few millimetres round
    auto around = [&]( const fp::V& aAt, double aMm )
                  {
                      const VECTOR2I c = iuV( aAt );
                      const int      r = iu( aMm );
                      return BOX2I( c - VECTOR2I( r, r ), VECTOR2I( 2 * r, 2 * r ) );
                  };

    for( const fp::Problem& p : aPlan.problems )
    {
        // The order crossings are listed below, net by net
        if( p.kind.rfind( "order crossings", 0 ) == 0 )
            continue;

        FIELD_METERS::PROBLEM q;
        q.m_kind = wxString::FromUTF8( p.kind );
        q.m_what = wxString::FromUTF8( p.what );
        q.m_count = p.count;

        if( p.kind == "plane slot" )
        {
            // The slot itself, end to end
            BOX2I box( iuV( aPlan.plane.run_from ), VECTOR2I( 0, 0 ) );
            box.Merge( iuV( aPlan.plane.run_to ) );
            box.Inflate( iu( 1.0 ) );
            q.m_box = box;
        }
        else if( p.at.x != 0 || p.at.y != 0 )
        {
            q.m_box = around( p.at, p.kind == "left out" ? 1.5 : 2.0 );
        }

        m.m_problems.push_back( q );
    }

    // Rails necked, stages skipped, the rails and their widths
    for( const fp::NeckOut& nk : aPlan.necks )
        m.m_necks.push_back( { wxString::FromUTF8( nk.net ), nk.width, nk.neck, nk.length } );

    for( const std::string& s : aPlan.skipped )
        m.m_skipped.push_back( wxString::FromUTF8( s ) );

    for( const fp::NetIn& n : aScene.m_scene.nets )
    {
        if( n.cls == fp::NetIn::RAIL )
            m.m_rails.emplace_back( wxString::FromUTF8( n.name ),
                                    n.width > 0 ? n.width : aScene.m_scene.rules.track );
    }

    // The planes: the ground first, then the power plane
    for( const fp::PlaneOut& pl : aPlan.planes )
    {
        FIELD_METERS::PLANE p;
        p.m_net = wxString::FromUTF8( pl.net );
        p.m_layer = wxString::FromUTF8( pl.layer );
        p.m_pads = pl.pads;
        p.m_unjoined = pl.unjoined;
        p.m_power = !aScene.m_scene.power_layer.empty() && pl.layer == aScene.m_scene.power_layer
                    && p.m_net != aScene.m_ground;
        p.m_region = !pl.outline.empty();
        p.m_priority = pl.priority;
        p.m_width = pl.width;
        p.m_note = wxString::FromUTF8( pl.note );
        p.m_outlines = (int) pl.outline.size();
        p.m_pieces = pl.pieces;
        p.m_minWidth = pl.min_width;

        for( const std::vector<fp::V>& loop : pl.outline )
        {
            double a = 0.0;

            for( size_t k = 0; k < loop.size(); k++ )
                a += fp::cross( loop[k], loop[( k + 1 ) % loop.size()] );

            p.m_area += std::fabs( a ) / 2;

            std::vector<VECTOR2D> pts;

            for( const fp::V& q : loop )
                pts.emplace_back( pcbIUScale.mmToIU( q.x ), pcbIUScale.mmToIU( q.y ) );

            p.m_outline.push_back( std::move( pts ) );
        }

        // Its holes (not poured): counted, and off a region's area (the background's plugs are
        // counted only: it has no outline to measure)
        for( const std::vector<std::vector<fp::V>>& holes : pl.holes )
        {
            for( const std::vector<fp::V>& loop : holes )
            {
                double a = 0.0;

                for( size_t k = 0; k < loop.size(); k++ )
                    a += fp::cross( loop[k], loop[( k + 1 ) % loop.size()] );

                if( p.m_region )
                    p.m_area -= std::fabs( a ) / 2;

                p.m_holes++;
            }
        }

        // The self-check's necks in its pour (each a "plane neck" problem too)
        for( const auto& [at, w] : pl.necks )
            p.m_necks.emplace_back( VECTOR2D( at.x, at.y ), w );

        // Its thin places (KiCad passes them: a note)
        for( const auto& [at, w] : pl.thin )
            p.m_thin.emplace_back( VECTOR2D( at.x, at.y ), w );

        // The core's own area (its outlines as traced) when it gives one
        if( pl.area > 0 )
            p.m_area = pl.area;

        // A region's rail is planned as a plane (a via from each pad to its region), not among
        // the rails' connections: its pads are counted on its plane
        if( p.m_region
            && std::find( aScene.m_rails.begin(), aScene.m_rails.end(), p.m_net )
                       != aScene.m_rails.end() )
        {
            const int conns = std::max( 0, pl.pads - 1 );

            m.m_railOf -= conns;
            m.m_needed -= conns;
        }

        m.m_planes.push_back( p );
    }

    // The planning phase's words: rails it wanted on the power layer but routed as tracks, and
    // on the other stack the wide rails that want a power layer.  (A plane in pieces is a
    // "power layer" problem too, and stays among the problems, not here.)
    for( const fp::Problem& p : aPlan.problems )
    {
        if( p.kind == "power layer" && p.what.find( "routed as tracks" ) != std::string::npos )
        {
            const std::string what = p.what;
            const size_t      cut = what.find( ": " );

            m.m_railsAsTracks.push_back( { wxString::FromUTF8( what.substr( 0, cut ) ),
                                           wxString::FromUTF8( cut == std::string::npos
                                                                       ? what
                                                                       : what.substr( cut + 2 ) ) } );
        }
        else if( p.kind == "wide rails" )
        {
            m.m_wideRails = wxString::FromUTF8( p.what );
        }
    }

    std::stable_sort( m.m_planes.begin(), m.m_planes.end(),
                      []( const FIELD_METERS::PLANE& a, const FIELD_METERS::PLANE& b )
                      {
                          return !a.m_power && b.m_power;
                      } );

    // The ground plane, the joins, the self-check
    m.m_planeCutPct = aPlan.plane.removed_pct;
    m.m_planeSlotMm = aPlan.plane.longest_run_mm;
    m.m_planeLayer = wxString::FromUTF8( aScene.m_scene.layer_names[FIELD_GROUND] );
    m.m_joins = aPlan.joins;
    m.m_joinsRounded = aPlan.joins_rounded;
    m.m_copperUnjoined = aPlan.copper_unjoined;

    if( aPlan.plane.longest_run_mm > 0 )
    {
        BOX2I box( iuV( aPlan.plane.run_from ), VECTOR2I( 0, 0 ) );
        box.Merge( iuV( aPlan.plane.run_to ) );
        box.Inflate( iu( 1.0 ) );
        m.m_planeSlot = box;
    }

    const FIELD_SHAPES& shapes = aShapes ? *aShapes : aScene.m_shapes;

    if( shapes.m_field )
    {
        for( const FIELD_CROSSING& x : FieldBandCrossings( shapes.m_spec, aScene.m_scene.pads,
                                                           aScene.m_scene.rules, &aPlan.bands,
                                                           aScene.SkipNets() ) )
        {
            FIELD_METERS::PROBLEM q;

            if( x.m_atHub )
            {
                q.m_kind = _( "band crossing at the hub" );
                q.m_what = wxString::Format( _( "band %s: %s over %s (a spoke under the band)" ),
                                             wxString::FromUTF8( x.m_band ),
                                             wxString::FromUTF8( x.m_netA ),
                                             wxString::FromUTF8( x.m_netB ) );
            }
            else
            {
                q.m_kind = _( "order crossing at the fan" );
                q.m_what = wxString::Format( _( "band %s: %s crosses %s" ),
                                             wxString::FromUTF8( x.m_band ),
                                             wxString::FromUTF8( x.m_netA ),
                                             wxString::FromUTF8( x.m_netB ) );
            }

            q.m_count = 1;
            q.m_box = around( x.m_at, 1.5 );
            m.m_problems.push_back( q );
        }
    }

    auto swapWords = [&]( const fp::PinSwap& w )
                     {
                         return wxString::Format( _( "%s %s.%s <-> %s.%s (%s, %s)" ),
                                                  w.kind == "hub" ? _( "hub" ) : _( "connector" ),
                                                  wxString::FromUTF8( w.ref ),
                                                  wxString::FromUTF8( w.pin_a ),
                                                  wxString::FromUTF8( w.ref ),
                                                  wxString::FromUTF8( w.pin_b ),
                                                  wxString::FromUTF8( w.net_a ),
                                                  wxString::FromUTF8( w.net_b ) );
                     };

    for( const fp::BandReport& b : aPlan.bands )
    {
        wxString line = wxString::Format( _( "band %s: %d lanes at %.2f mm from %s into %s; "
                                             "peel %.0f/%.0f deg, arcs %.1f to %.1f mm; "
                                             "%d crossings at the hub, %d at the fan" ),
                                          wxString::FromUTF8( b.band ), b.lanes, b.pitch,
                                          wxString::FromUTF8( b.from ),
                                          wxString::FromUTF8( b.to ), b.alpha_plus,
                                          b.alpha_minus, b.r_min, b.r_max,
                                          b.hub_order_crossings, b.fan_order_crossings );

        if( b.peeled )
            line += wxString::Format( _( "; %d nets peeled off" ), b.peeled );

        m.m_bands.push_back( line );

        // The swaps that would remove the crossings: words only
        if( !b.swap_plan.empty() )
        {
            wxString plan = wxString::Format( _( "  pin swaps for band %s, %d crossings -> %d:" ),
                                              wxString::FromUTF8( b.band ),
                                              b.hub_order_crossings, b.crossings_after_plan );

            for( const fp::PinSwap& w : b.swap_plan )
                plan += wxS( "\n    " ) + swapWords( w );

            m.m_bands.push_back( plan );
        }
        else if( !b.swaps.empty() )
        {
            m.m_bands.push_back( wxString::Format( _( "  best single pin swap for band %s: %s, "
                                                      "%d crossings -> %d" ),
                                                   wxString::FromUTF8( b.band ),
                                                   swapWords( b.swaps.front() ),
                                                   b.hub_order_crossings, b.swaps.front().after ) );
        }
    }

    return m;
}


int FieldSelfCheck( fp::Plan& aPlan, const FIELD_SCENE& aScene )
{
    std::map<std::string, int> real;

    try
    {
        real = fp::copper_joins( aScene.m_scene, aPlan );
    }
    catch( const std::exception& )
    {
        return 0;
    }

    std::map<std::string, int> pads, missing;

    for( const fp::PadIn& p : aScene.m_scene.pads )
        pads[p.net]++;

    for( const fp::LeftOut& lo : aPlan.left_out )
        missing[lo.net] += lo.missing;

    int taken = 0;

    for( const wxString& name : aScene.m_signals )
    {
        const std::string net( name.ToUTF8() );
        const int         claimed = pads[net] - 1 - missing[net];
        auto              it = real.find( net );
        const int         got = it == real.end() ? 0 : it->second;

        if( claimed <= 0 || got >= claimed )
            continue;

        const int d = claimed - got;

        aPlan.done -= d;
        aPlan.copper_unjoined += d;
        taken += d;

        fp::LeftOut lo;
        lo.net = net;
        lo.missing = d;
        lo.reason = "planned, but its copper does not join (self-check before commit)";
        aPlan.left_out.push_back( lo );
    }

    return taken;
}


bool FieldPlanWorse( const FIELD_METERS& aNew, int aOldConnections, int aOldNeeded,
                     int aOldLeftOut )
{
    const int leftOut = (int) ( aNew.m_leftOut.size() + aNew.m_stuckPads.size() );

    // Missing, not made: a net change can lower what there is to connect
    return aNew.m_needed - aNew.m_connections > aOldNeeded - aOldConnections
           || leftOut > aOldLeftOut;
}


// ---- The overlay's families ----


std::vector<VECTOR2D> FieldPathPoints( const fp::Path& aPath )
{
    std::vector<VECTOR2D> out;

    auto add = [&]( const fp::V& aP )
               {
                   VECTOR2D q( pcbIUScale.mmToIU( aP.x ), pcbIUScale.mmToIU( aP.y ) );

                   if( out.empty() || ( out.back() - q ).EuclideanNorm() > 1.0 )
                       out.push_back( q );
               };

    for( const fp::Prim& q : aPath.p )
    {
        add( q.a );

        if( q.arc )
        {
            const int n = std::clamp( (int) std::ceil( q.length() / 0.25 ), 2, 96 );

            for( int k = 1; k < n; k++ )
                add( q.at( (double) k / n ) );
        }

        add( q.b );
    }

    return out;
}


FIELD_FAMILIES FieldFamilies( const fp::ChartSpec& aChart, const BOX2I& aBoard, double aPitchMm,
                              int aMaxLines )
{
    FIELD_FAMILIES out;

    fp::Box box;
    box.add( mmV( aBoard.GetOrigin() ) );
    box.add( mmV( aBoard.GetEnd() ) );

    fp::Chart chart;

    try
    {
        chart = fp::make_chart( aChart, box );
    }
    catch( const std::exception& )
    {
        return out;
    }

    // The u and v the board spans: its edge sampled through the chart
    double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300;
    const int samples = 64;

    for( int k = 0; k <= samples; k++ )
    {
        const double t = (double) k / samples;

        for( fp::V p : { fp::V( box.x0 + ( box.x1 - box.x0 ) * t, box.y0 ),
                         fp::V( box.x0 + ( box.x1 - box.x0 ) * t, box.y1 ),
                         fp::V( box.x0, box.y0 + ( box.y1 - box.y0 ) * t ),
                         fp::V( box.x1, box.y0 + ( box.y1 - box.y0 ) * t ),
                         fp::V( box.x0 + ( box.x1 - box.x0 ) * t,
                                box.y0 + ( box.y1 - box.y0 ) * t ) } )
        {
            double u, v;
            chart.fwd( p, u, v );
            umin = std::min( umin, u );
            umax = std::max( umax, u );
            vmin = std::min( vmin, v );
            vmax = std::max( vmax, v );
        }
    }

    const bool hub = chart.kind == fp::Chart::HUB;

    if( hub )
    {
        // Every angle; radii from the hub out to the far corner
        umin = 0;
        umax = chart.periodic > 0 ? chart.periodic : umax;
        vmax = 0;

        for( fp::V c : { fp::V( box.x0, box.y0 ), fp::V( box.x1, box.y0 ),
                         fp::V( box.x0, box.y1 ), fp::V( box.x1, box.y1 ) } )
        {
            vmax = std::max( vmax, fp::dist( c, chart.hub ) );
        }

        vmin = 0;
    }

    const double pitch = std::max( 0.05, aPitchMm );
    const double spanV = std::max( vmax - vmin, pitch );
    const double spanU = std::max( umax - umin, pitch );
    const double stepV = pitch * std::max( 1.0, std::ceil( spanV / pitch / aMaxLines ) );
    const double stepU = pitch * std::max( 1.0, std::ceil( spanU / pitch / aMaxLines ) );

    out.m_step = stepV;

    const BOX2D clip( VECTOR2D( aBoard.GetOrigin() ), VECTOR2D( aBoard.GetSize() ) );

    // A polyline cut to the board's box (the pieces inside kept)
    auto keep = [&]( const std::vector<VECTOR2D>& aPts,
                     std::vector<std::vector<VECTOR2D>>& aInto )
                {
                    std::vector<VECTOR2D> cur;

                    for( const VECTOR2D& p : aPts )
                    {
                        if( clip.Contains( p ) )
                        {
                            cur.push_back( p );
                        }
                        else if( !cur.empty() )
                        {
                            if( cur.size() >= 2 )
                                aInto.push_back( cur );

                            cur.clear();
                        }
                    }

                    if( cur.size() >= 2 )
                        aInto.push_back( cur );
                };

    // Lanes: v constant, multiples of the step from the shape (both sides)
    try
    {
        const double v0 = std::ceil( vmin / stepV ) * stepV;

        for( double v = v0; v <= vmax; v += stepV )
        {
            if( hub && v < stepV / 2 )
                continue;

            // Sampled densely enough that the box cut keeps a lane's curve
            fp::Path lane = chart.lane( umin, umax, v );
            std::vector<VECTOR2D> pts;
            fp::Path dense;

            for( const fp::Prim& q : lane.p )
            {
                if( q.arc )
                {
                    dense.p.push_back( q );
                    continue;
                }

                const int n = std::clamp( (int) std::ceil( q.length() / 1.0 ), 1, 400 );

                for( int k = 0; k < n; k++ )
                    dense.p.push_back( fp::Prim::line( q.at( (double) k / n ),
                                                       q.at( (double) ( k + 1 ) / n ) ) );
            }

            keep( FieldPathPoints( dense ), out.m_lanes );
        }

        // Hops: u constant, straight
        const double u0 = std::ceil( umin / stepU ) * stepU;

        for( double u = u0; u <= umax; u += stepU )
        {
            fp::Path hop = chart.hop( u, hub ? 0.0 : vmin, vmax );
            fp::Path dense;

            for( const fp::Prim& q : hop.p )
            {
                const int n = std::clamp( (int) std::ceil( q.length() / 1.0 ), 1, 400 );

                for( int k = 0; k < n; k++ )
                    dense.p.push_back( fp::Prim::line( q.at( (double) k / n ),
                                                       q.at( (double) ( k + 1 ) / n ) ) );
            }

            keep( FieldPathPoints( dense ), out.m_hops );
        }

        // The drawn curve itself (a stroke): its v = 0 lane between its ends
        if( !hub && chart.kind == fp::Chart::STROKE )
            out.m_shape = FieldPathPoints( chart.lane( 0, chart.cv.S * chart.scale, 0 ) );
    }
    catch( const std::exception& )
    {
    }

    return out;
}


// ---- Bands ----


std::vector<fp::PinnedLane> FieldBandLanes( const fp::FieldSpec& aSpec,
                                            const std::vector<fp::PadIn>& aPads,
                                            const fp::Rules& aRules,
                                            std::vector<fp::BandReport>* aReports,
                                            const std::vector<std::string>& aSkipNets )
{
    std::vector<fp::BandReport> reports;
    std::vector<fp::PinnedLane> out;

    try
    {
        // As the planner calls it: the pitch and the gap between dots its own, every hub pin
        // on the ring of dots but the ground's, rings drawn back, the split chosen, peels
        fp::BandOptions          opt;
        std::vector<fp::HubDot>  others;

        opt.skip_nets = aSkipNets;
        out = fp::build_bands( aSpec, aPads, aRules.track + aRules.clearance,
                               aRules.via + aRules.clearance + 0.06, reports, opt, others );
    }
    catch( const std::exception& )
    {
        out.clear();
    }

    if( aReports )
        *aReports = reports;

    return out;
}


std::vector<FIELD_CROSSING> FieldBandCrossings( const fp::FieldSpec& aSpec,
                                                const std::vector<fp::PadIn>& aPads,
                                                const fp::Rules& aRules,
                                                const std::vector<fp::BandReport>* aPlanned,
                                                const std::vector<std::string>& aSkipNets )
{
    std::vector<FIELD_CROSSING> out;

    auto shapeOf = [&]( const std::string& aId ) -> const fp::ShapeSpec*
                   {
                       for( const fp::ShapeSpec& s : aSpec.shapes )
                       {
                           if( s.id == aId )
                               return &s;
                       }

                       return nullptr;
                   };

    // Round the hub: the core's own crossings (a spoke under another band net's ring), as
    // planned, else as the bands would be built now
    std::vector<fp::BandReport> built;

    if( !aPlanned )
    {
        FieldBandLanes( aSpec, aPads, aRules, &built, aSkipNets );
        aPlanned = &built;
    }

    for( const fp::BandReport& b : *aPlanned )
    {
        for( const fp::BandCrossing& c : b.crossings )
            out.push_back( { b.band, true, c.over, c.under, c.at } );
    }

    for( const fp::ShapeSpec& band : aSpec.shapes )
    {
        if( band.type != "stroke" || !band.band.on )
            continue;

        // This band alone (its hub, its gathers): its pinned lanes, rank by rank
        fp::FieldSpec one;
        one.blend = aSpec.blend;
        one.least_radius = aSpec.least_radius;
        one.shapes.push_back( band );

        const fp::GatherSpec* fan = nullptr;
        const fp::ShapeSpec*  hub = nullptr;

        for( const fp::GatherSpec& g : aSpec.gathers )
        {
            if( g.to == band.id && shapeOf( g.from ) )
            {
                hub = shapeOf( g.from );
                one.gathers.push_back( g );
            }
            else if( g.from == band.id && !shapeOf( g.to ) )
            {
                if( !g.peel )
                    fan = &g;

                one.gathers.push_back( g );
            }
        }

        if( !hub || !fan )
            continue;

        one.shapes.push_back( *hub );

        std::vector<fp::PinnedLane> lanes = FieldBandLanes( one, aPads, aRules, nullptr,
                                                            aSkipNets );

        if( lanes.empty() )
            continue;

        std::sort( lanes.begin(), lanes.end(),
                   []( const fp::PinnedLane& a, const fp::PinnedLane& b )
                   {
                       return a.rank < b.rank;
                   } );

        fp::Curve curve;

        try
        {
            fp::ChartSpec cs;
            cs.type = "stroke";
            cs.points = band.points;
            cs.polyline = band.polyline;
            cs.radius = band.radius;
            cs.pieces = band.pieces;

            fp::Box sb;

            for( const fp::Prim& q : band.pieces )
                sb.add( q.box() );

            for( const fp::V& q : band.points )
                sb.add( q );

            for( const fp::V& q : band.polyline )
                sb.add( q );

            curve = fp::make_chart( cs, sb.grown( 20 ) ).cv;
        }
        catch( const std::exception& )
        {
            continue;
        }

        // At the fan: the pads' order across the band against the band's (a peeled net leaves
        // before the fan)
        std::set<std::string> peelParts;

        for( const fp::GatherSpec& g : one.gathers )
        {
            if( g.peel )
                peelParts.insert( g.to );
        }

        auto peeled = [&]( const std::string& aNet )
                      {
                          for( const fp::PadIn& p : aPads )
                          {
                              if( p.net == aNet && peelParts.count( p.ref ) )
                                  return true;
                          }

                          return false;
                      };

        struct END
        {
            std::string net;
            double      lat = 0;
            fp::V       at;
        };

        std::vector<END> ends;

        for( const fp::PinnedLane& pl : lanes )
        {
            if( peeled( pl.net ) )
                continue;

            for( const fp::PadIn& p : aPads )
            {
                if( p.net == pl.net && p.ref == fan->to )
                {
                    ends.push_back( { pl.net,
                                      fp::dot( fp::V( p.x, p.y ) - curve.p1, fp::perp( curve.t1 ) ),
                                      fp::V( p.x, p.y ) } );
                    break;
                }
            }
        }

        for( size_t i = 0; i < ends.size(); i++ )
        {
            for( size_t j = i + 1; j < ends.size(); j++ )
            {
                if( ends[i].lat < ends[j].lat - 1e-9 )
                {
                    out.push_back( { band.id, false, ends[i].net, ends[j].net,
                                     ( ends[i].at + ends[j].at ) * 0.5 } );
                }
            }
        }
    }

    return out;
}


// ---- A field's families ----


FIELD_FAMILIES FieldFamilies( const FIELD_SHAPES& aShapes, const BOX2I& aBoard,
                              const fp::Rules& aRules, const std::vector<fp::PadIn>* aPads,
                              int aMaxLines, const std::vector<std::string>& aSkipNets )
{
    const double pitch = std::max( 0.05, aRules.track + aRules.clearance );

    if( !aShapes.m_field )
        return FieldFamilies( aShapes.m_chart, aBoard, pitch, aMaxLines );

    FIELD_FAMILIES out;
    fp::FieldSpec  spec = aShapes.m_spec;

    fp::Box box;
    box.add( mmV( aBoard.GetOrigin() ) );
    box.add( mmV( aBoard.GetEnd() ) );

    // The bands' pinned lanes, and their corridors kept as the planner keeps them
    if( aPads )
    {
        for( const fp::PinnedLane& pl : FieldBandLanes( spec, *aPads, aRules, &out.m_bands, aSkipNets ) )
        {
            FIELD_FAMILIES::BAND_LANE lane;
            lane.m_net = wxString::FromUTF8( pl.net );
            lane.m_pts = FieldPathPoints( pl.path );
            out.m_bandLanes.push_back( std::move( lane ) );
        }

        for( fp::ShapeSpec& s : spec.shapes )
        {
            if( !s.band.on || s.inner >= 0 )
                continue;

            for( const fp::BandReport& b : out.m_bands )
            {
                if( b.band == s.id && b.lanes > 0 )
                    s.inner = ( b.lanes - 1 ) / 2.0 * b.pitch + b.pitch / 2 + pitch;
            }
        }
    }

    std::unique_ptr<fp::FieldGrid> grid;

    try
    {
        grid = std::make_unique<fp::FieldGrid>( spec, box, pitch );
    }
    catch( const std::exception& e )
    {
        out.m_why = wxString::FromUTF8( e.what() );
        return out;
    }

    const BOX2D clip( VECTOR2D( aBoard.GetOrigin() ), VECTOR2D( aBoard.GetSize() ) );

    auto keep = [&]( const std::vector<VECTOR2D>& aPts,
                     std::vector<std::vector<VECTOR2D>>& aInto )
                {
                    std::vector<VECTOR2D> cur;

                    for( const VECTOR2D& p : aPts )
                    {
                        if( clip.Contains( p ) )
                        {
                            cur.push_back( p );
                        }
                        else if( !cur.empty() )
                        {
                            if( cur.size() >= 2 )
                                aInto.push_back( cur );

                            cur.clear();
                        }
                    }

                    if( cur.size() >= 2 )
                        aInto.push_back( cur );
                };

    // Lines cut to a millimetre, so the box cut keeps a lane's curve
    auto dense = [&]( const fp::Path& aPath )
                 {
                     fp::Path d;

                     for( const fp::Prim& q : aPath.p )
                     {
                         if( q.arc )
                         {
                             d.p.push_back( q );
                             continue;
                         }

                         const int n = std::clamp( (int) std::ceil( q.length() / 1.0 ), 1, 400 );

                         for( int k = 0; k < n; k++ )
                         {
                             d.p.push_back( fp::Prim::line( q.at( (double) k / n ),
                                                            q.at( (double) ( k + 1 ) / n ) ) );
                         }
                     }

                     return FieldPathPoints( d );
                 };

    try
    {
        // Levels from the lowest lane to the board's far corners
        const double vlow = std::max( grid->lane_min(), 0.05 );
        double       vmax = vlow;

        for( fp::V c : { fp::V( box.x0, box.y0 ), fp::V( box.x1, box.y0 ), fp::V( box.x0, box.y1 ),
                         fp::V( box.x1, box.y1 ) } )
        {
            vmax = std::max( vmax, std::fabs( grid->level( c ) ) );
        }

        const double step = pitch * std::max( 1.0, std::ceil( ( vmax - vlow ) / pitch / aMaxLines ) );

        out.m_step = step;

        for( double v = std::ceil( vlow / step ) * step; v <= vmax; v += step )
        {
            if( v < vlow )
                continue;

            for( const fp::LaneSet::Comp& c : grid->lanes( v ).comps )
            {
                fp::Path path;
                path.p = c.p;
                keep( dense( path ), out.m_lanes );
            }
        }

        // Hops: each shape's normals, from the shape out to their seam
        for( int k = 0; k < grid->nshapes(); k++ )
        {
            double u0, u1;
            grid->shape_range( k, u0, u1 );

            for( double u = u0 + step / 2; u < u1; u += step )
            {
                fp::V foot, dir;
                int   s;

                if( !grid->hop_ray( u, foot, dir, s ) )
                    continue;

                // Only hops whose foot is on the board
                if( foot.x < box.x0 - 1 || foot.x > box.x1 + 1 || foot.y < box.y0 - 1
                    || foot.y > box.y1 + 1 )
                {
                    continue;
                }

                const double e = std::min( grid->hop_end( u ), 150.0 );

                if( e <= 0.3 )
                    continue;

                keep( dense( fp::Path::seg( foot, foot + dir * e ) ), out.m_hops );
            }
        }

        // The strokes as the field has them
        for( const fp::ShapeSpec& s : spec.shapes )
        {
            if( s.type != "stroke" )
                continue;

            fp::ChartSpec cs;
            cs.type = "stroke";
            cs.points = s.points;
            cs.polyline = s.polyline;
            cs.radius = s.radius;
            cs.pieces = s.pieces;

            const fp::Chart ch = fp::make_chart( cs, box );
            out.m_curves.push_back( FieldPathPoints( ch.lane( 0, ch.cv.S * ch.scale, 0 ) ) );
        }

        for( const fp::FieldGrid::Saddle& sd : grid->saddles() )
            out.m_saddles.push_back( iuV( sd.at ) );
    }
    catch( const std::exception& e )
    {
        out.m_why = wxString::FromUTF8( e.what() );
    }

    return out;
}
