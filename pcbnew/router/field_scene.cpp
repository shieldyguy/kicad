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
#include <map>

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

    const fp::Rules& r = aS.rules;

    for( double x : { r.track, r.clearance, r.via, r.drill, r.edge, r.hole_clearance } )
        h.d( x );

    for( const fp::NetIn& n : aS.nets )
    {
        h.s( n.name );
        h.i( n.cls );
        h.d( n.width );
    }

    for( const fp::PadIn& p : aS.pads )
    {
        h.s( p.ref );
        h.s( p.num );
        h.s( p.net );

        for( double x : { p.x, p.y, p.fx, p.fy, p.w, p.h, p.r } )
            h.d( x );

        h.i( p.tht );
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

    const fp::Options& o = aS.opt;

    for( double x : { o.front_join, o.radius, o.fan_radius, o.fan_slope, o.tail_bias, o.via_cost } )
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

    auto hasPour = [&]( PCB_LAYER_ID aLayer )
                   {
                       for( const ZONE* zone : aBoard->Zones() )
                       {
                           if( !zone->GetIsRuleArea() && !zone->IsTeardropArea()
                               && zone->IsOnLayer( aLayer ) && zone->GetNetCode() > 0 )
                           {
                               return true;
                           }
                       }

                       return false;
                   };

    PCB_LAYER_ID front = named( aSettings.m_front );
    PCB_LAYER_ID ground = named( aSettings.m_ground );
    PCB_LAYER_ID lane = named( aSettings.m_lane );
    PCB_LAYER_ID hop = named( aSettings.m_hop );

    if( front == UNDEFINED_LAYER )
        front = F_Cu;

    if( hop == UNDEFINED_LAYER )
        hop = front == B_Cu ? F_Cu : B_Cu;

    if( ground == UNDEFINED_LAYER )
    {
        for( PCB_LAYER_ID layer : inner )
        {
            if( hasPour( layer ) && layer != lane )
            {
                ground = layer;
                break;
            }
        }

        if( ground == UNDEFINED_LAYER )
        {
            for( PCB_LAYER_ID layer : inner )
            {
                if( aBoard->GetLayerType( layer ) == LT_POWER && layer != lane )
                {
                    ground = layer;
                    break;
                }
            }
        }

        if( ground == UNDEFINED_LAYER )
        {
            ground = inner.front() != lane ? inner.front() : inner.back();
            out.m_notes.push_back( wxString::Format( _( "no inner layer holds a ground pour: "
                                                        "%s is taken as the ground plane" ),
                                                     aBoard->GetLayerName( ground ) ) );
        }
    }

    if( lane == UNDEFINED_LAYER )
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

    std::set<PCB_LAYER_ID> distinct( std::begin( out.m_layer ), std::end( out.m_layer ) );

    if( distinct.size() != 4 || distinct.count( UNDEFINED_LAYER ) )
        out.m_problem = _( "the four roles (parts, ground plane, lanes, hops) need four different "
                           "copper layers" );

    return out;
}


// ---- The scene ----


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

    // Points closer than a micron are one point
    std::vector<fp::V> pts;

    for( const VECTOR2I& p : shape->m_points )
    {
        fp::V q = mmV( p );

        if( pts.empty() || fp::dist( pts.back(), q ) > 1e-3 )
            pts.push_back( q );
    }

    if( pts.size() < 2 )
    {
        if( aWhy )
            *aWhy = _( "the stroke has no length" );

        return false;
    }

    aOut.type = "stroke";

    if( pts.size() == 2 )
        aOut.pieces.push_back( fp::Prim::line( pts[0], pts[1] ) );
    else if( aDef.m_settings.m_bendRadius > 0 )
    {
        aOut.polyline = pts;
        aOut.radius = aDef.m_settings.m_bendRadius;
    }
    else
    {
        aOut.points = pts;
    }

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
                    : wxString::Format( _( "no ground pour on %s: add one for %s (its pads get "
                                           "vias to the plane)" ),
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

            if( !tht && !pad->IsOnLayer( L[FIELD_FRONT] ) )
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
                                          : L[FIELD_FRONT], foot );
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

    if( dflt && dflt->HasClearance() )
        clearance = std::max( clearance, dflt->GetClearance() );

    for( const wxString& name : firstSeen )
    {
        if( padCount[name] < 2 )
            continue;

        const NETINFO_ITEM* net = aBoard->FindNet( name );
        const NETCLASS*     nc = net ? net->GetNetClass() : nullptr;

        if( nc && nc->HasClearance() )
            clearance = std::max( clearance, nc->GetClearance() );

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

    for( const wxString& name : aOut.m_signals )
    {
        fp::NetIn n;
        n.name = utf8( name );
        n.cls = fp::NetIn::SIGNAL;
        sc.nets.push_back( n );
        aOut.m_signalOf += padCount[name] - 1;
    }

    for( const auto& [name, width] : rails )
    {
        fp::NetIn n;
        n.name = utf8( name );
        n.cls = fp::NetIn::RAIL;
        n.width = width;
        sc.nets.push_back( n );
        aOut.m_rails.push_back( name );
        aOut.m_railOf += padCount[name] - 1;
    }

    if( !aOut.m_ground.IsEmpty() )
    {
        fp::NetIn n;
        n.name = utf8( aOut.m_ground );
        n.cls = fp::NetIn::GROUND;
        sc.nets.push_back( n );
    }

    for( const wxString& name : aOut.m_marked )
        sc.marked.push_back( utf8( name ) );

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

    // The options (the core's defaults, as its own cases run)
    sc.opt.radius = std::max( 0.05, st.m_minRadius );
    sc.opt.rounds = std::max( 1, st.m_rounds );

    aOut.m_key = sceneKey( sc );

    if( aOut.m_signals.empty() && aOut.m_rails.empty() )
    {
        aOut.m_why = _( "no net has two pads to join" );
        return false;
    }

    wxString why;

    if( !FieldChart( aDef, sc.chart, &why ) )
    {
        aOut.m_why = why;
        return false;
    }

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

                const VECTOR2I m = iuV( p.m );

                if( p.r > 20.0 && ( onPad( a, layer ) || onPad( b, layer ) ) )
                {
                    line( a, m );
                    line( m, b );
                    continue;
                }

                // Too flat to keep its middle off the chord in whole nanometres: a line
                if( a == b || m == a || m == b )
                {
                    line( a, b );
                    continue;
                }

                PCB_ARC* arc = new PCB_ARC( aBoard );
                arc->SetStart( a );
                arc->SetMid( m );
                arc->SetEnd( b );
                arc->SetWidth( width );
                arc->SetLayer( layer );
                arc->SetNet( net );
                out.push_back( arc );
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


// ---- Meters ----


FIELD_METERS FieldMeters( const fp::Plan& aPlan, const FIELD_SCENE& aScene, const BOARD* aBoard )
{
    FIELD_METERS m;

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

    return m;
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
