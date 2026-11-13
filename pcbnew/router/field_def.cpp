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

#include <algorithm>
#include <limits>
#include <set>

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


bool FIELD_SHAPE::HasBandNet( const wxString& aNet ) const
{
    return std::find( m_bandNets.begin(), m_bandNets.end(), aNet ) != m_bandNets.end();
}


bool FIELD_SHAPE::IsPeeled( const wxString& aNet ) const
{
    for( const FIELD_PEEL& peel : m_peels )
    {
        if( std::find( peel.m_nets.begin(), peel.m_nets.end(), aNet ) != peel.m_nets.end() )
            return true;
    }

    return false;
}


const FIELD_SHAPE* FIELD_DEF::Planned() const
{
    for( const FIELD_SHAPE& shape : m_shapes )
    {
        if( shape.Complete() )
            return &shape;
    }

    return nullptr;
}


int FIELD_DEF::Complete() const
{
    int n = 0;

    for( const FIELD_SHAPE& shape : m_shapes )
        n += shape.Complete() ? 1 : 0;

    return n;
}


int FIELD_DEF::Find( const wxString& aId ) const
{
    for( int k = 0; k < (int) m_shapes.size(); k++ )
    {
        if( m_shapes[k].m_id == aId )
            return k;
    }

    return -1;
}


wxString FIELD_DEF::NewId( FIELD_SHAPE::KIND aKind ) const
{
    const wxString stem = aKind == FIELD_SHAPE::KIND::HUB ? wxS( "hub" ) : wxS( "stroke" );

    for( int n = 1;; n++ )
    {
        const wxString id = wxString::Format( wxS( "%s%d" ), stem, n );

        if( Find( id ) < 0 )
            return id;
    }
}


void FIELD_DEF::Tidy()
{
    // Ids: given where missing, made unique where repeated
    std::set<wxString> seen;

    for( FIELD_SHAPE& shape : m_shapes )
    {
        if( shape.m_id.IsEmpty() || seen.count( shape.m_id ) )
        {
            shape.m_id.clear();

            const wxString stem = shape.IsHub() ? wxS( "hub" ) : wxS( "stroke" );

            for( int n = 1;; n++ )
            {
                const wxString id = wxString::Format( wxS( "%s%d" ), stem, n );

                if( !seen.count( id ) && Find( id ) < 0 )
                {
                    shape.m_id = id;
                    break;
                }
            }
        }

        seen.insert( shape.m_id );
    }

    for( FIELD_SHAPE& shape : m_shapes )
    {
        if( shape.IsHub() )
        {
            shape.m_from.clear();
            shape.m_bandNets.clear();
            shape.m_peels.clear();
            shape.m_oldBand = false;
            continue;
        }

        if( shape.IsTail() )
        {
            const int hub = Find( shape.m_from );

            if( hub < 0 || !m_shapes[hub].IsHub() || m_shapes[hub].m_points.empty() )
            {
                shape.m_from.clear();
            }
            else if( !shape.m_points.empty() )
            {
                // The tail leaves from its hub: its first point is the hub's
                shape.m_points.front() = m_shapes[hub].m_points.front();
                shape.m_oldSnaps.erase( 0 );
            }
        }

        // A band only on a tail, each net once; a peel's nets only the band's, each in one peel
        if( !shape.CanBand() )
            shape.m_bandNets.clear();

        std::set<wxString> named;
        std::vector<wxString> nets;

        for( const wxString& net : shape.m_bandNets )
        {
            if( !net.IsEmpty() && named.insert( net ).second )
                nets.push_back( net );
        }

        shape.m_bandNets = nets;

        std::set<wxString> peeled;

        for( FIELD_PEEL& peel : shape.m_peels )
        {
            std::vector<wxString> keep;

            for( const wxString& net : peel.m_nets )
            {
                if( named.count( net ) && peeled.insert( net ).second )
                    keep.push_back( net );
            }

            peel.m_nets = keep;
        }

        // (an old save's peel by part keeps its place until it is converted)
        std::erase_if( shape.m_peels,
                       []( const FIELD_PEEL& aPeel )
                       {
                           return aPeel.m_nets.empty() && aPeel.m_oldReference.IsEmpty()
                                  && aPeel.m_oldFootprint == niluuid;
                       } );

        if( !shape.CanBand() )
            shape.m_peels.clear();
    }
}


bool FIELD_DEF::HasOldParts() const
{
    for( const FIELD_SHAPE& shape : m_shapes )
    {
        if( !shape.m_oldSnaps.empty() || shape.m_oldBand )
            return true;

        for( const FIELD_PEEL& peel : shape.m_peels )
        {
            if( !peel.m_oldReference.IsEmpty() || peel.m_oldFootprint != niluuid )
                return true;
        }
    }

    return false;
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

        // An old save's snaps, kept only until they are converted (FieldMigrate())
        if( !shape.m_oldSnaps.empty() )
        {
            json snaps = json::array();

            for( const auto& [index, snap] : shape.m_oldSnaps )
            {
                snaps.push_back( { { "index", index },
                                   { "fp", utf8( snap.m_footprint.AsString() ) },
                                   { "ref", utf8( snap.m_reference ) },
                                   { "offset", point( snap.m_offset ) } } );
            }

            s["snaps"] = snaps;
        }

        s["id"] = utf8( shape.m_id );

        if( shape.m_kind == FIELD_SHAPE::KIND::STROKE )
        {
            s["round"] = json::array( { shape.m_roundStart, shape.m_roundEnd } );
            s["from"] = utf8( shape.m_from );
            // The band: its nets by name (an old save's band flag until it is converted)
            json band = json::array();

            for( const wxString& net : shape.m_bandNets )
                band.push_back( utf8( net ) );

            if( shape.m_bandNets.empty() && shape.m_oldBand )
                s["band"] = true;
            else
                s["band"] = band;

            s["bend"] = shape.m_bend;
            s["band_pitch"] = shape.m_bandPitch;
            s["ring_pitch"] = shape.m_ringPitch;
            s["first_ring"] = shape.m_firstRing;
            s["peel"] = shape.m_peel;
            s["approach"] = shape.m_approach;
            s["fan"] = shape.m_fan;

            if( !shape.m_peels.empty() )
            {
                json peels = json::array();

                for( const FIELD_PEEL& peel : shape.m_peels )
                {
                    json nets = json::array();

                    for( const wxString& net : peel.m_nets )
                        nets.push_back( utf8( net ) );

                    json p = { { "nets", nets }, { "approach", peel.m_approach } };

                    // An old save's part, kept only until it is converted
                    if( !peel.m_oldReference.IsEmpty() || peel.m_oldFootprint != niluuid )
                    {
                        p["fp"] = utf8( peel.m_oldFootprint.AsString() );
                        p["ref"] = utf8( peel.m_oldReference );
                    }

                    peels.push_back( p );
                }

                s["peels"] = peels;
            }
        }

        s["inner"] = shape.m_inner;

        if( shape.m_strength != 1.0 )
            s["strength"] = shape.m_strength;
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
                      { "rounds", st.m_rounds },
                      { "move_parts", st.m_moveParts },
                      { "budget_s", st.m_budget },
                      { "keep_back_clear", st.m_keepBackClear },
                      { "stack", utf8( st.m_stack ) },
                      { "power_net", utf8( st.m_powerNet ) },
                      { "plane_nets", utf8( st.m_planeNets ) },
                      { "track_nets", utf8( st.m_trackNets ) },
                      { "plane_grow", st.m_planeGrow },
                      { "plane_neck", st.m_planeNeck },
                      { "plane_min_width", st.m_planeMinWidth },
                      { "plane_background_width", st.m_planeBackgroundWidth },
                      { "plane_bridge", st.m_planeBridge },
                      { "plane_sliver", st.m_planeSliver },
                      { "plane_close", st.m_planeClose },
                      { "plane_antipad_gap", st.m_planeAntipadGap } };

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
                shape.m_oldSnaps[sn.value( "index", 0 )] = snap;
            }

            // Version 2: ids, ends, tails, bands and per-shape lengths (version 1 had none)
            const FIELD_SHAPE dfltShape;

            shape.m_id = str( s, "id" );
            if( auto it = s.find( "round" ); it != s.end() && it->is_array() && it->size() == 2 )
            {
                shape.m_roundStart = ( *it )[0].get<bool>();
                shape.m_roundEnd = ( *it )[1].get<bool>();
            }
            else if( it != s.end() && it->is_boolean() )
            {
                shape.m_roundStart = shape.m_roundEnd = it->get<bool>();
            }

            shape.m_from = str( s, "from" );

            // The band: its nets by name (an old save: true, the nets then found from parts)
            if( auto it = s.find( "band" ); it != s.end() && it->is_array() )
            {
                for( const json& n : *it )
                {
                    if( n.is_string() )
                        shape.m_bandNets.push_back( wxString::FromUTF8( n.get<std::string>() ) );
                }
            }
            else if( it != s.end() && it->is_boolean() )
            {
                shape.m_oldBand = it->get<bool>();
            }

            shape.m_bend = num( s, "bend", dfltShape.m_bend );
            shape.m_inner = num( s, "inner", dfltShape.m_inner );
            shape.m_strength = num( s, "strength", dfltShape.m_strength );

            if( !( shape.m_strength > 0 ) )
                shape.m_strength = dfltShape.m_strength;
            shape.m_bandPitch = num( s, "band_pitch", dfltShape.m_bandPitch );
            shape.m_ringPitch = num( s, "ring_pitch", dfltShape.m_ringPitch );
            shape.m_firstRing = num( s, "first_ring", dfltShape.m_firstRing );
            shape.m_peel = num( s, "peel", dfltShape.m_peel );
            shape.m_approach = num( s, "approach", dfltShape.m_approach );
            shape.m_fan = num( s, "fan", dfltShape.m_fan );

            for( const json& pj : s.value( "peels", json::array() ) )
            {
                FIELD_PEEL peel;

                if( pj.contains( "fp" ) || pj.contains( "ref" ) )
                {
                    peel.m_oldFootprint = pj.contains( "fp" ) ? KIID( str( pj, "fp" ) ) : niluuid;
                    peel.m_oldReference = str( pj, "ref" );
                }

                peel.m_approach = num( pj, "approach", peel.m_approach );

                for( const json& n : pj.value( "nets", json::array() ) )
                {
                    if( n.is_string() )
                        peel.m_nets.push_back( wxString::FromUTF8( n.get<std::string>() ) );
                }

                shape.m_peels.push_back( peel );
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
        st.m_moveParts = s.contains( "move_parts" ) && s["move_parts"].is_boolean()
                                 ? s["move_parts"].get<bool>()
                                 : dflt.m_moveParts;
        st.m_budget = std::max( 0.0, num( s, "budget_s", dflt.m_budget ) );
        st.m_keepBackClear = s.contains( "keep_back_clear" ) && s["keep_back_clear"].is_boolean()
                                     ? s["keep_back_clear"].get<bool>()
                                     : dflt.m_keepBackClear;
        st.m_stack = str( s, "stack" );
        st.m_powerNet = str( s, "power_net" );
        st.m_planeNets = str( s, "plane_nets" );
        st.m_trackNets = str( s, "track_nets" );
        st.m_planeGrow = num( s, "plane_grow", dflt.m_planeGrow );
        st.m_planeNeck = num( s, "plane_neck", dflt.m_planeNeck );
        st.m_planeMinWidth = num( s, "plane_min_width", dflt.m_planeMinWidth );

        if( st.m_planeNeck <= 0 )
            st.m_planeNeck = dflt.m_planeNeck;

        st.m_planeBackgroundWidth = num( s, "plane_background_width", dflt.m_planeBackgroundWidth );
        st.m_planeBridge = num( s, "plane_bridge", dflt.m_planeBridge );
        st.m_planeSliver = num( s, "plane_sliver", dflt.m_planeSliver );
        st.m_planeClose = num( s, "plane_close", dflt.m_planeClose );
        st.m_planeAntipadGap = num( s, "plane_antipad_gap", dflt.m_planeAntipadGap );

        if( st.m_planeMinWidth <= 0 )
            st.m_planeMinWidth = dflt.m_planeMinWidth;

        if( st.m_planeBackgroundWidth <= 0 )
            st.m_planeBackgroundWidth = dflt.m_planeBackgroundWidth;

        if( st.m_planeBridge <= 0 )
            st.m_planeBridge = dflt.m_planeBridge;

        if( st.m_planeSliver < 0 )
            st.m_planeSliver = dflt.m_planeSliver;

        if( st.m_planeClose < 0 )
            st.m_planeClose = dflt.m_planeClose;

        if( st.m_planeAntipadGap < 0 )
            st.m_planeAntipadGap = dflt.m_planeAntipadGap;

        if( st.m_stack != FIELD_STACK_LANES && st.m_stack != FIELD_STACK_POWER )
            st.m_stack.clear();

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

    def.Tidy();
    *this = def;
    return true;
}


// ---- The editor ----


namespace
{

/// The distance from aP to the segment aA-aB.
double segDist( const VECTOR2I& aP, const VECTOR2I& aA, const VECTOR2I& aB )
{
    const VECTOR2D p( aP ), a( aA ), b( aB );
    const VECTOR2D ab = b - a;
    const double   l2 = ab.SquaredEuclideanNorm();
    double         t = l2 > 0 ? ( p - a ).Dot( ab ) / l2 : 0.0;

    t = std::clamp( t, 0.0, 1.0 );
    return ( p - ( a + ab * t ) ).EuclideanNorm();
}

} // namespace


int FIELD_EDITOR::HubAt( const VECTOR2I& aPos ) const
{
    int    best = -1;
    double bestDist = std::numeric_limits<double>::max();

    for( int s = 0; s < (int) m_def.m_shapes.size(); s++ )
    {
        const FIELD_SHAPE& shape = m_def.m_shapes[s];

        if( !shape.IsHub() || shape.m_points.empty() )
            continue;

        const double d = ( shape.m_points.front() - aPos ).EuclideanNorm();

        if( d <= m_reach && d < bestDist )
        {
            best = s;
            bestDist = d;
        }
    }

    return best;
}


int FIELD_EDITOR::DropHub( const VECTOR2I& aPos )
{
    FIELD_SHAPE hub;
    hub.m_kind = FIELD_SHAPE::KIND::HUB;
    hub.m_id = m_def.NewId( FIELD_SHAPE::KIND::HUB );
    hub.m_points.push_back( aPos );

    m_def.m_shapes.push_back( hub );
    m_drawing = -1;
    m_selected = (int) m_def.m_shapes.size() - 1;
    return m_selected;
}


void FIELD_EDITOR::PenClick( const VECTOR2I& aPos )
{
    if( m_drawing < 0 || m_drawing >= (int) m_def.m_shapes.size() )
    {
        FIELD_SHAPE stroke;
        stroke.m_kind = FIELD_SHAPE::KIND::STROKE;
        stroke.m_id = m_def.NewId( FIELD_SHAPE::KIND::STROKE );

        const int hub = HubAt( aPos );

        if( hub >= 0 )
        {
            // Pulled out of a hub: its tail
            stroke.m_points.push_back( m_def.m_shapes[hub].m_points.front() );
            stroke.m_from = m_def.m_shapes[hub].m_id;
        }
        else
        {
            stroke.m_points.push_back( aPos );
        }

        m_def.m_shapes.push_back( stroke );
        m_drawing = (int) m_def.m_shapes.size() - 1;
        m_selected = m_drawing;
        return;
    }

    FIELD_SHAPE& stroke = m_def.m_shapes[m_drawing];

    // A second click on the same spot (a double-click's first half lands twice) adds nothing
    if( !stroke.m_points.empty() && stroke.m_points.back() == aPos )
        return;

    stroke.m_points.push_back( aPos );
}


void FIELD_EDITOR::PenBack()
{
    if( m_drawing < 0 || m_drawing >= (int) m_def.m_shapes.size() )
        return;

    FIELD_SHAPE& stroke = m_def.m_shapes[m_drawing];

    if( stroke.m_points.size() > 1 )
        stroke.m_points.pop_back();
}


void FIELD_EDITOR::PenCancel()
{
    if( m_drawing >= 0 && m_drawing < (int) m_def.m_shapes.size() )
        erase( m_drawing );

    m_drawing = -1;
    m_hover.reset();
}


bool FIELD_EDITOR::PenFinish()
{
    if( m_drawing < 0 || m_drawing >= (int) m_def.m_shapes.size() )
    {
        m_drawing = -1;
        return false;
    }

    const int shapeIndex = m_drawing;
    m_drawing = -1;
    m_hover.reset();

    FIELD_SHAPE& stroke = m_def.m_shapes[shapeIndex];

    if( stroke.m_points.size() < 2 )
    {
        erase( shapeIndex );
        return false;
    }

    const int last = (int) stroke.m_points.size() - 1;
    const int hub = HubAt( stroke.m_points[last] );

    if( hub >= 0 && !stroke.IsTail() )
    {
        // Dropped on a hub: the stroke becomes its tail, turned round to leave from it
        std::reverse( stroke.m_points.begin(), stroke.m_points.end() );
        stroke.m_from = m_def.m_shapes[hub].m_id;
    }

    m_def.Tidy();
    m_selected = shapeIndex;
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
            // A tail's first point is its hub's handle
            if( i == 0 && shape.IsTail() )
                continue;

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


int FIELD_EDITOR::HitShape( const VECTOR2I& aPos, int aReach ) const
{
    if( std::optional<std::pair<int, int>> h = HitHandle( aPos, aReach ) )
        return h->first;

    int    best = -1;
    double bestDist = std::numeric_limits<double>::max();

    for( int s = 0; s < (int) m_def.m_shapes.size(); s++ )
    {
        const FIELD_SHAPE& shape = m_def.m_shapes[s];

        for( size_t i = 1; shape.m_kind == FIELD_SHAPE::KIND::STROKE && i < shape.m_points.size();
             i++ )
        {
            const double d = segDist( aPos, shape.m_points[i - 1], shape.m_points[i] );

            if( d <= aReach && d < bestDist )
            {
                bestDist = d;
                best = s;
            }
        }
    }

    return best;
}


void FIELD_EDITOR::MovePoint( int aShape, int aIndex, const VECTOR2I& aPos, bool aDrop )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() )
        return;

    FIELD_SHAPE& shape = m_def.m_shapes[aShape];

    if( aIndex < 0 || aIndex >= (int) shape.m_points.size() )
        return;

    const bool hub = shape.IsHub();
    const int  last = (int) shape.m_points.size() - 1;
    const bool end = hub || aIndex == 0 || aIndex == last;

    // A stroke's end dropped on a hub's handle: the stroke becomes its tail (not while it
    // passes over)
    const int onHub = !hub && end && aDrop ? HubAt( aPos ) : -1;

    if( onHub >= 0 && !( shape.IsTail() && aIndex == last ) )
    {
        shape.m_points[aIndex] = m_def.m_shapes[onHub].m_points.front();

        if( aIndex == last && !shape.IsTail() )
            std::reverse( shape.m_points.begin(), shape.m_points.end() );

        shape.m_from = m_def.m_shapes[onHub].m_id;
    }
    else
    {
        shape.m_points[aIndex] = aPos;

        // A tail's first point pulled away from its hub (on the drop): the stroke is free
        if( aIndex == 0 && shape.IsTail() && aDrop )
        {
            const int h = m_def.Find( shape.m_from );

            if( h >= 0 && ( m_def.m_shapes[h].m_points.front() - aPos ).EuclideanNorm() > m_reach )
                shape.m_from.clear();
        }
    }

    m_def.Tidy();
}


void FIELD_EDITOR::MoveShape( int aShape, const VECTOR2I& aDelta )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() )
        return;

    FIELD_SHAPE& shape = m_def.m_shapes[aShape];

    for( size_t i = 0; i < shape.m_points.size(); i++ )
    {
        // A tail's first point stays on its hub
        if( i == 0 && shape.IsTail() )
            continue;

        shape.m_points[i] += aDelta;
    }

    m_def.Tidy();
}


void FIELD_EDITOR::erase( int aShape )
{
    m_def.m_shapes.erase( m_def.m_shapes.begin() + aShape );

    if( m_selected == aShape )
        m_selected = -1;
    else if( m_selected > aShape )
        m_selected--;

    if( m_drawing == aShape )
        m_drawing = -1;
    else if( m_drawing > aShape )
        m_drawing--;

    m_def.Tidy();
}


void FIELD_EDITOR::DeletePoint( int aShape, int aIndex )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() )
        return;

    FIELD_SHAPE& shape = m_def.m_shapes[aShape];

    if( aIndex < 0 || aIndex >= (int) shape.m_points.size() )
        return;

    if( shape.IsHub() || shape.m_points.size() <= 2 )
    {
        erase( aShape );
        return;
    }

    shape.m_points.erase( shape.m_points.begin() + aIndex );

    // The first point of a tail gone: the stroke is free
    if( aIndex == 0 )
        shape.m_from.clear();

    m_def.Tidy();
}


void FIELD_EDITOR::DeleteShape( int aShape )
{
    if( aShape >= 0 && aShape < (int) m_def.m_shapes.size() )
        erase( aShape );
}


bool FIELD_EDITOR::ToggleRound( int aShape, int aEnd )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() || m_def.m_shapes[aShape].IsHub() )
        return false;

    FIELD_SHAPE& shape = m_def.m_shapes[aShape];

    if( aEnd == 0 )
    {
        shape.m_roundStart = !shape.m_roundStart;
    }
    else if( aEnd == 1 )
    {
        shape.m_roundEnd = !shape.m_roundEnd;
    }
    else
    {
        const bool round = !( shape.m_roundStart && shape.m_roundEnd );
        shape.m_roundStart = shape.m_roundEnd = round;
    }

    return true;
}


bool FIELD_EDITOR::SetBand( int aShape, const std::vector<wxString>& aNets )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() || !m_def.m_shapes[aShape].CanBand() )
        return false;

    m_def.m_shapes[aShape].m_bandNets = aNets;
    m_def.Tidy();
    return true;
}


bool FIELD_EDITOR::ToggleBandNet( int aShape, const wxString& aNet )
{
    if( aNet.IsEmpty() || aShape < 0 || aShape >= (int) m_def.m_shapes.size()
        || !m_def.m_shapes[aShape].CanBand() )
    {
        return false;
    }

    std::vector<wxString>& nets = m_def.m_shapes[aShape].m_bandNets;
    auto                   it = std::find( nets.begin(), nets.end(), aNet );

    if( it != nets.end() )
        nets.erase( it );
    else
        nets.push_back( aNet );

    m_def.Tidy();
    return true;
}


bool FIELD_EDITOR::TogglePeelNet( int aShape, const wxString& aNet )
{
    if( aShape < 0 || aShape >= (int) m_def.m_shapes.size() )
        return false;

    FIELD_SHAPE& band = m_def.m_shapes[aShape];

    if( !band.IsBand() || !band.HasBandNet( aNet ) )
        return false;

    for( FIELD_PEEL& peel : band.m_peels )
    {
        auto it = std::find( peel.m_nets.begin(), peel.m_nets.end(), aNet );

        if( it != peel.m_nets.end() )
        {
            peel.m_nets.erase( it );
            m_def.Tidy();
            return true;
        }
    }

    if( band.m_peels.empty() )
        band.m_peels.emplace_back();

    band.m_peels.front().m_nets.push_back( aNet );
    m_def.Tidy();
    return true;
}


void FIELD_EDITOR::Clear()
{
    m_def.m_shapes.clear();
    m_drawing = -1;
    m_selected = -1;
    m_hover.reset();
}
