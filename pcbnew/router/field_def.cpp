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

#include "field_def.h"

#include <limits>

#include <nlohmann/json.hpp>

#include <board.h>
#include <footprint.h>
#include <trigo.h>

using json = nlohmann::json;


namespace
{

std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


wxString str( const json& aJson, const char* aKey )
{
    auto it = aJson.find( aKey );
    return it != aJson.end() && it->is_string() ? wxString::FromUTF8( it->get<std::string>() )
                                                 : wxString();
}


double num( const json& aJson, const char* aKey, double aDefault )
{
    auto it = aJson.find( aKey );
    return it != aJson.end() && it->is_number() ? it->get<double>() : aDefault;
}


json point( const VECTOR2I& aP )
{
    return json::array( { aP.x, aP.y } );
}


VECTOR2I point( const json& aJson )
{
    return VECTOR2I( aJson.at( 0 ).get<int>(), aJson.at( 1 ).get<int>() );
}

} // namespace


const FIELD_SHAPE* FIELD_DEF::Planned() const
{
    for( const FIELD_SHAPE& shape : m_shapes )
    {
        if( shape.Complete() )
            return &shape;
    }

    return nullptr;
}


FOOTPRINT* FieldSnapFootprint( const BOARD* aBoard, const FIELD_SNAP& aSnap )
{
    if( !aBoard )
        return nullptr;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        if( fp->m_Uuid == aSnap.m_footprint )
            return fp;
    }

    if( !aSnap.m_reference.IsEmpty() )
        return aBoard->FindFootprintByReference( aSnap.m_reference );

    return nullptr;
}


FIELD_SNAP FieldMakeSnap( const FOOTPRINT* aFootprint, const VECTOR2I& aPoint )
{
    FIELD_SNAP snap;
    snap.m_footprint = aFootprint->m_Uuid;
    snap.m_reference = aFootprint->GetReference();

    VECTOR2I offset = aPoint - aFootprint->GetPosition();
    RotatePoint( offset, -aFootprint->GetOrientation() );
    snap.m_offset = offset;
    return snap;
}


VECTOR2I FieldSnapPoint( const FOOTPRINT* aFootprint, const FIELD_SNAP& aSnap )
{
    VECTOR2I offset = aSnap.m_offset;
    RotatePoint( offset, aFootprint->GetOrientation() );
    return aFootprint->GetPosition() + offset;
}


FOOTPRINT* FieldFootprintAt( const BOARD* aBoard, const VECTOR2I& aPos )
{
    if( !aBoard )
        return nullptr;

    FOOTPRINT* best = nullptr;
    double     bestArea = 0;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        const SHAPE_POLY_SET& court = fp->GetCourtyard( fp->GetSide() == B_Cu ? B_CrtYd
                                                                              : F_CrtYd );
        bool in = false;
        BOX2I box;

        if( court.OutlineCount() > 0 )
        {
            in = court.Contains( aPos );
            box = court.BBox();
        }
        else
        {
            box = fp->GetBoundingBox( false );
            in = box.Contains( aPos );
        }

        if( !in )
            continue;

        const double area = (double) box.GetWidth() * box.GetHeight();

        if( !best || area < bestArea )
        {
            best = fp;
            bestArea = area;
        }
    }

    return best;
}


bool FIELD_DEF::FollowSnaps( const BOARD* aBoard )
{
    bool moved = false;

    for( FIELD_SHAPE& shape : m_shapes )
    {
        for( const auto& [index, snap] : shape.m_snaps )
        {
            if( index < 0 || index >= (int) shape.m_points.size() )
                continue;

            if( FOOTPRINT* fp = FieldSnapFootprint( aBoard, snap ) )
            {
                VECTOR2I at = FieldSnapPoint( fp, snap );

                if( at != shape.m_points[index] )
                {
                    shape.m_points[index] = at;
                    moved = true;
                }
            }
        }
    }

    return moved;
}


void FIELD_DEF::Move( const VECTOR2I& aDelta )
{
    for( FIELD_SHAPE& shape : m_shapes )
    {
        for( VECTOR2I& p : shape.m_points )
            p += aDelta;
    }
}


std::string FIELD_DEF::ToJson() const
{
    json j;
    j["version"] = VERSION;

    json shapes = json::array();

    for( const FIELD_SHAPE& shape : m_shapes )
    {
        json s;
        s["kind"] = shape.m_kind == FIELD_SHAPE::KIND::HUB ? "hub" : "stroke";

        json pts = json::array();

        for( const VECTOR2I& p : shape.m_points )
            pts.push_back( point( p ) );

        s["points"] = pts;

        json snaps = json::array();

        for( const auto& [index, snap] : shape.m_snaps )
        {
            snaps.push_back( { { "index", index },
                               { "fp", utf8( snap.m_footprint.AsString() ) },
                               { "ref", utf8( snap.m_reference ) },
                               { "offset", point( snap.m_offset ) } } );
        }

        s["snaps"] = snaps;
        shapes.push_back( s );
    }

    j["shapes"] = shapes;
    j["blend"] = m_blend;

    const FIELD_SETTINGS& st = m_settings;

    j["layers"] = { { "front", utf8( st.m_front ) },
                    { "ground", utf8( st.m_ground ) },
                    { "lane", utf8( st.m_lane ) },
                    { "hop", utf8( st.m_hop ) } };

    json rails = json::object();

    for( const auto& [net, width] : st.m_railWidths )
        rails[utf8( net )] = width;

    j["settings"] = { { "pitch", st.m_pitch },
                      { "track", st.m_track },
                      { "clearance", st.m_clearance },
                      { "via", st.m_via },
                      { "drill", st.m_drill },
                      { "min_radius", st.m_minRadius },
                      { "hub_radius", st.m_hubRadius },
                      { "bend_radius", st.m_bendRadius },
                      { "marked_nets", utf8( st.m_markedNets ) },
                      { "marked_classes", utf8( st.m_markedClasses ) },
                      { "rail_widths", rails },
                      { "rounds", st.m_rounds } };

    return j.dump();
}


bool FIELD_DEF::FromJson( const std::string& aJson )
{
    json j = json::parse( aJson, nullptr, false );

    if( j.is_discarded() || !j.is_object() )
        return false;

    FIELD_DEF def;

    try
    {
        for( const json& s : j.value( "shapes", json::array() ) )
        {
            FIELD_SHAPE shape;
            shape.m_kind = s.value( "kind", std::string( "hub" ) ) == "stroke"
                                   ? FIELD_SHAPE::KIND::STROKE
                                   : FIELD_SHAPE::KIND::HUB;

            for( const json& p : s.value( "points", json::array() ) )
                shape.m_points.push_back( point( p ) );

            for( const json& sn : s.value( "snaps", json::array() ) )
            {
                FIELD_SNAP snap;
                snap.m_footprint = KIID( str( sn, "fp" ) );
                snap.m_reference = str( sn, "ref" );
                snap.m_offset = point( sn.at( "offset" ) );
                shape.m_snaps[sn.value( "index", 0 )] = snap;
            }

            def.m_shapes.push_back( shape );
        }

        def.m_blend = num( j, "blend", 0.0 );

        const json layers = j.value( "layers", json::object() );
        FIELD_SETTINGS& st = def.m_settings;

        st.m_front = str( layers, "front" );
        st.m_ground = str( layers, "ground" );
        st.m_lane = str( layers, "lane" );
        st.m_hop = str( layers, "hop" );

        const json s = j.value( "settings", json::object() );
        const FIELD_SETTINGS dflt;

        st.m_pitch = num( s, "pitch", dflt.m_pitch );
        st.m_track = num( s, "track", dflt.m_track );
        st.m_clearance = num( s, "clearance", dflt.m_clearance );
        st.m_via = num( s, "via", dflt.m_via );
        st.m_drill = num( s, "drill", dflt.m_drill );
        st.m_minRadius = num( s, "min_radius", dflt.m_minRadius );
        st.m_hubRadius = num( s, "hub_radius", dflt.m_hubRadius );
        st.m_bendRadius = num( s, "bend_radius", dflt.m_bendRadius );
        st.m_markedNets = str( s, "marked_nets" );
        st.m_markedClasses = str( s, "marked_classes" );
        st.m_rounds = (int) num( s, "rounds", dflt.m_rounds );

        const json rails = s.value( "rail_widths", json::object() );

        for( const auto& [net, width] : rails.items() )
        {
            if( width.is_number() )
                st.m_railWidths[wxString::FromUTF8( net )] = width.get<double>();
        }
    }
    catch( const std::exception& )
    {
        return false;
    }

    *this = def;
    return true;
}


// ---- The editor ----


void FIELD_EDITOR::DropHub( const VECTOR2I& aPos, const FOOTPRINT* aOn )
{
    FIELD_SHAPE hub;
    hub.m_kind = FIELD_SHAPE::KIND::HUB;

    if( aOn )
    {
        hub.m_points.push_back( aOn->GetPosition() );
        hub.m_snaps[0] = FieldMakeSnap( aOn, aOn->GetPosition() );
    }
    else
    {
        hub.m_points.push_back( aPos );
    }

    m_def.m_shapes = { hub };
    m_drawing = false;
}


void FIELD_EDITOR::PenClick( const VECTOR2I& aPos, const FOOTPRINT* aOn )
{
    if( !m_drawing )
    {
        FIELD_SHAPE stroke;
        stroke.m_kind = FIELD_SHAPE::KIND::STROKE;
        stroke.m_points.push_back( aPos );

        // The first end on a footprint (a connector): it follows the footprint
        if( aOn )
            stroke.m_snaps[0] = FieldMakeSnap( aOn, aPos );

        m_def.m_shapes = { stroke };
        m_drawing = true;
        return;
    }

    FIELD_SHAPE& stroke = m_def.m_shapes.front();

    // A second click on the same spot (a double-click's first half lands twice) adds nothing
    if( !stroke.m_points.empty() && stroke.m_points.back() == aPos )
        return;

    stroke.m_points.push_back( aPos );
}


bool FIELD_EDITOR::PenFinish( const FOOTPRINT* aLastOn )
{
    if( !m_drawing )
        return false;

    m_drawing = false;
    m_hover.reset();

    FIELD_SHAPE& stroke = m_def.m_shapes.front();

    if( stroke.m_points.size() < 2 )
    {
        m_def.m_shapes.clear();
        return false;
    }

    // The last end on a footprint: snapped (inner points never are)
    if( aLastOn )
    {
        const int last = (int) stroke.m_points.size() - 1;
        stroke.m_snaps[last] = FieldMakeSnap( aLastOn, stroke.m_points[last] );
    }

    return true;
}


std::optional<std::pair<int, int>> FIELD_EDITOR::HitHandle( const VECTOR2I& aPos,
                                                           int aReach ) const
{
    std::optional<std::pair<int, int>> best;
    double                             bestDist = std::numeric_limits<double>::max();

    for( int s = 0; s < (int) m_def.m_shapes.size(); s++ )
    {
        const FIELD_SHAPE& shape = m_def.m_shapes[s];

        for( int i = 0; i < (int) shape.m_points.size(); i++ )
        {
            const double d = ( shape.m_points[i] - aPos ).EuclideanNorm();

            if( d <= aReach && d < bestDist )
            {
                bestDist = d;
                best = std::make_pair( s, i );
            }
        }
    }

    return best;
}


void FIELD_EDITOR::MovePoint( int aShape, int aIndex, const VECTOR2I& aPos, const FOOTPRINT* aOn )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() )
        return;

    FIELD_SHAPE& shape = m_def.m_shapes[aShape];

    if( aIndex < 0 || aIndex >= (int) shape.m_points.size() )
        return;

    const bool end = shape.m_kind == FIELD_SHAPE::KIND::HUB || aIndex == 0
                     || aIndex == (int) shape.m_points.size() - 1;

    shape.m_snaps.erase( aIndex );

    if( aOn && end )
    {
        // A hub snaps to the footprint's centre; a stroke's end where it was dropped
        const VECTOR2I at = shape.m_kind == FIELD_SHAPE::KIND::HUB ? aOn->GetPosition() : aPos;

        shape.m_points[aIndex] = at;
        shape.m_snaps[aIndex] = FieldMakeSnap( aOn, at );
    }
    else
    {
        shape.m_points[aIndex] = aPos;
    }
}


void FIELD_EDITOR::DeletePoint( int aShape, int aIndex )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() )
        return;

    FIELD_SHAPE& shape = m_def.m_shapes[aShape];

    if( aIndex < 0 || aIndex >= (int) shape.m_points.size() )
        return;

    if( shape.m_kind == FIELD_SHAPE::KIND::HUB || shape.m_points.size() <= 2 )
    {
        m_def.m_shapes.erase( m_def.m_shapes.begin() + aShape );
        return;
    }

    shape.m_points.erase( shape.m_points.begin() + aIndex );

    // Snaps follow their points' new indices
    std::map<int, FIELD_SNAP> snaps;

    for( const auto& [index, snap] : shape.m_snaps )
    {
        if( index < aIndex )
            snaps[index] = snap;
        else if( index > aIndex )
            snaps[index - 1] = snap;
    }

    shape.m_snaps = snaps;
}


void FIELD_EDITOR::Clear()
{
    m_def.m_shapes.clear();
    m_drawing = false;
    m_hover.reset();
}
