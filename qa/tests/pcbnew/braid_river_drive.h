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

#ifndef BRAID_RIVER_DRIVE_H
#define BRAID_RIVER_DRIVE_H

/**
 * BraidDrive's river bundle: {"name": "R", "river": {...}, "steps": [...]}.  The river is built
 * by PNS::BRAID_RIVER_BUILD from the board's pads and a spine drawn in the job, its copper goes
 * into the board as loose tracks, arcs and vias, and the bundle's steps that follow are the
 * board's (drc).  See BRAID_DRIVE.md, "Rivers".
 */

#include <board.h>
#include <board_design_settings.h>
#include <connectivity/connectivity_data.h>
#include <footprint.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_track.h>
#include <project/net_settings.h>
#include <ratsnest/ratsnest_data.h>
#include <netclass.h>

#include <router/pns_braid_river.h>

#include <nlohmann/json.hpp>

#include <chrono>
#include <cmath>
#include <set>
#include <string>
#include <vector>

namespace BRAID_RIVER_DRIVE
{

using json = nlohmann::ordered_json;

inline double mm( double aIU )
{
    return std::round( aIU ) / 1e6;
}


inline json pt( const VECTOR2I& aP )
{
    return json::array( { aP.x / 1e6, aP.y / 1e6 } );
}


/// How a trace leaves a pad: along its long axis away from its footprint's middle, or for a
/// pad near square the axis nearer the way out; zero for a round pad on its footprint's middle.
inline VECTOR2D outward( const PAD* aPad )
{
    const FOOTPRINT* fp = aPad->GetParentFootprint();

    if( !fp )
        return VECTOR2D();

    const VECTOR2D  rel = VECTOR2D( aPad->GetPosition() - fp->GetPosition() );
    const VECTOR2I  size = aPad->GetSize( PADSTACK::ALL_LAYERS );
    const double    a = aPad->GetOrientation().AsRadians();
    const VECTOR2D  ax( std::cos( a ), -std::sin( a ) );   // the pad's own x, on the board
    const VECTOR2D  ay( -ax.y, ax.x );

    if( rel.EuclideanNorm() < 1000.0 )
        return VECTOR2D();

    VECTOR2D axis;
    const double ratio = (double) std::max( size.x, size.y ) / std::max( 1, std::min( size.x, size.y ) );

    if( ratio > 1.3 )
        axis = size.x > size.y ? ax : ay;
    else
        axis = std::abs( rel.Dot( ax ) ) >= std::abs( rel.Dot( ay ) ) ? ax : ay;

    const double side = rel.Dot( axis );

    if( std::abs( side ) < 1000.0 )
        return VECTOR2D();

    return side > 0 ? axis : -axis;
}


/**
 * Build the river aJob["river"] describes on aBoard and add its copper.  aMade gets every item
 * added (for the DRC's "accepted_copper").  The result has the plan, the measures, and why
 * not when it did not build.
 */
inline bool Run( BOARD* aBoard, const json& aRiver, json& aResult, std::set<const PCB_TRACK*>& aMade,
                 std::string& aWhy )
{
    using BUILD = PNS::BRAID_RIVER_BUILD;
    using CLOCK = std::chrono::steady_clock;

    std::vector<VECTOR2I> spine;

    for( const json& p : aRiver.at( "spine" ) )
    {
        spine.emplace_back( pcbIUScale.mmToIU( p.at( 0 ).get<double>() ),
                            pcbIUScale.mmToIU( p.at( 1 ).get<double>() ) );
    }

    if( spine.size() < 2 )
    {
        aWhy = "a river's spine needs two vertices";
        return false;
    }

    const std::string startRef = aRiver.value( "start", std::string() );
    const std::string endRef = aRiver.value( "end", std::string() );

    std::set<std::string> exclude = { "GND" };

    if( aRiver.contains( "exclude" ) )
        exclude = aRiver["exclude"].get<std::set<std::string>>();

    std::set<std::string> only;

    if( aRiver.contains( "nets" ) )
        only = aRiver["nets"].get<std::set<std::string>>();

    std::shared_ptr<NETCLASS> nc = aBoard->GetDesignSettings().m_NetSettings->GetDefaultNetclass();

    BUILD::PARAMS params;
    auto mmOr = [&]( const char* aKey, int aDefault ) -> int
    {
        const double v = aRiver.value( aKey, 0.0 );
        return v > 0 ? pcbIUScale.mmToIU( v ) : aDefault;
    };

    params.m_trackWidth = mmOr( "track_width", nc->GetTrackWidth() );
    params.m_clearance = mmOr( "clearance", nc->GetClearance() );
    params.m_viaDiameter = mmOr( "via_diameter", nc->GetViaDiameter() );
    params.m_viaDrill = mmOr( "via_drill", nc->GetViaDrill() );
    params.m_cornerRadius = mmOr( "corner_radius", 0 );
    params.m_lead = aRiver.value( "lead", params.m_lead );
    params.m_reach = mmOr( "reach", (int) params.m_reach );
    params.m_localLength = mmOr( "local_length", (int) params.m_localLength );
    params.m_crossLength = mmOr( "cross_length", (int) params.m_crossLength );
    params.m_eventGap = mmOr( "event_gap", 0 );
    params.m_reuseGap = mmOr( "reuse_gap", 0 );
    params.m_endRoom = mmOr( "end_room", (int) params.m_endRoom );
    params.m_extraLanes = aRiver.value( "extra_lanes", 0 );
    params.m_freeStartOrder = aRiver.value( "free_start_order", true );
    params.m_arcs = aRiver.value( "arcs", true );
    params.m_peelHandle = aRiver.value( "handle", params.m_peelHandle );

    // ---- The board's pads
    std::vector<BUILD::PAD> pads;
    std::vector<PAD*>       padOf;
    std::set<int>           signalNets;
    std::map<int, int>      padCount;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        const std::string ref = std::string( fp->GetReference().ToUTF8() );

        for( PAD* pad : fp->Pads() )
        {
            if( pad->GetAttribute() == PAD_ATTRIB::NPTH || pad->GetNetCode() <= 0 )
                continue;

            const std::string name = std::string( pad->GetNetname().ToUTF8() );

            if( exclude.count( name ) || ( !only.empty() && !only.count( name ) ) )
                continue;

            padCount[pad->GetNetCode()]++;

            BUILD::PAD p;
            p.m_id = (int) pads.size();
            p.m_net = pad->GetNetCode();
            p.m_pos = pad->GetPosition();
            p.m_size = pad->GetSize( PADSTACK::ALL_LAYERS );
            p.m_orient = pad->GetOrientation().AsRadians();
            p.m_eitherLayer = pad->GetAttribute() == PAD_ATTRIB::PTH;
            p.m_outward = outward( pad );
            p.m_atStart = ref == startRef;
            p.m_atEnd = ref == endRef;
            p.m_name = ref + "." + std::string( pad->GetNumber().ToUTF8() );
            pads.push_back( p );
            padOf.push_back( pad );
        }
    }

    for( const auto& [code, count] : padCount )
    {
        if( count >= 2 )
            signalNets.insert( code );
    }

    const CLOCK::time_point t0 = CLOCK::now();
    BUILD                   build( spine, pads, params );
    const double            ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

    aResult["build_ms"] = ms;

    if( !build.IsValid() || !build.Plan() )
    {
        aWhy = "the river did not build (no nets, or no spine)";
        return false;
    }

    const PNS::BRAID_RIVER& plan = *build.Plan();
    auto netName = [&]( int aCode ) { return std::string( aBoard->FindNet( aCode )->GetNetname().ToUTF8() ); };

    // ---- Commit the copper
    int tracks = 0, arcs = 0, vias = 0;
    std::map<std::string, int> byWhat;

    for( const BUILD::NET_RESULT& r : build.Nets() )
    {
        NETINFO_ITEM* net = aBoard->FindNet( r.m_net );

        for( const BUILD::PIECE& piece : r.m_pieces )
        {
            byWhat[piece.m_what]++;

            if( piece.m_kind == BUILD::PIECE_KIND::VIA )
            {
                PCB_VIA* via = new PCB_VIA( aBoard );
                via->SetPosition( piece.m_pos );
                via->SetWidth( PADSTACK::ALL_LAYERS, params.m_viaDiameter );
                via->SetDrill( params.m_viaDrill );
                via->SetViaType( VIATYPE::THROUGH );
                via->SetLayerPair( F_Cu, B_Cu );
                via->SetNet( net );
                aBoard->Add( via, ADD_MODE::APPEND, true );
                aMade.insert( via );
                vias++;
                continue;
            }

            const PCB_LAYER_ID layer = piece.m_layer == 0 ? F_Cu : B_Cu;
            const SHAPE_LINE_CHAIN& line = piece.m_line;

            for( int k = 0; k < line.SegmentCount(); k++ )
            {
                if( line.IsArcSegment( k ) )
                    continue;

                const SEG seg = line.CSegment( k );

                if( seg.A == seg.B )
                    continue;

                PCB_TRACK* t = new PCB_TRACK( aBoard );
                t->SetStart( seg.A );
                t->SetEnd( seg.B );
                t->SetWidth( params.m_trackWidth );
                t->SetLayer( layer );
                t->SetNet( net );
                aBoard->Add( t, ADD_MODE::APPEND, true );
                aMade.insert( t );
                tracks++;
            }

            for( size_t k = 0; k < line.ArcCount(); k++ )
            {
                PCB_ARC* a = new PCB_ARC( aBoard, &line.Arc( k ) );
                a->SetWidth( params.m_trackWidth );
                a->SetLayer( layer );
                a->SetNet( net );
                aBoard->Add( a, ADD_MODE::APPEND, true );
                aMade.insert( a );
                arcs++;
            }
        }
    }

    aBoard->BuildConnectivity();

    // ---- Measures
    std::shared_ptr<CONNECTIVITY_DATA> conn = aBoard->GetConnectivity();

    auto connected = [&]( int aCode )
    {
        RN_NET* rn = conn->GetRatsnestForNet( aCode );

        if( !rn )
            return true;

        for( const CN_EDGE& e : rn->GetUnsortedEdges() )
        {
            if( e.IsVisible() )
                return false;
        }

        return true;
    };

    std::map<std::string, int> status;
    json                       nets = json::array();
    int                        riverNets = 0, riverConnected = 0, allConnected = 0;

    for( const BUILD::NET_RESULT& r : build.Nets() )
    {
        status[r.m_status]++;
        const bool ok = connected( r.m_net );
        allConnected += ok;

        const PNS::BRAID_RIVER::RUN* run = plan.RunOf( r.m_net );
        json                         j = { { "net", netName( r.m_net ) }, { "status", r.m_status },
                                           { "connected", ok } };

        if( run )
        {
            riverNets++;
            riverConnected += ok;
            j["lane"] = run->m_lane;
            j["s_mm"] = json::array( { mm( run->m_s0 ), mm( run->m_s1 ) } );
            json evs = json::array();

            for( int ei : run->m_events )
            {
                const PNS::BRAID_RIVER::EVENT& e = plan.Events()[ei];
                json je = { { "kind", PNS::BRAID_RIVER::KindName( e.m_kind ) },
                            { "side", PNS::BRAID_RIVER::SideName( e.m_side ) },
                            { "s_mm", mm( e.m_s ) },
                            { "pad", pads[e.m_contact].m_name },
                            { "dives", e.m_dives },
                            { "vias", e.m_vias } };

                if( e.m_unresolved )
                    je["unresolved"] = true;

                if( !e.m_crossed.empty() )
                {
                    json crossed = json::array();

                    for( int c : e.m_crossed )
                        crossed.push_back( netName( c ) );

                    je["crossed"] = crossed;
                }

                evs.push_back( je );
            }

            j["events"] = evs;
        }

        nets.push_back( j );
    }

    // Width along the run, against the least it could be
    json   profile = json::array();
    double widest = 0.0;
    int    mostLanes = 0, mostNets = 0;

    for( double s = 0.0; s <= build.Length(); s += 1e6 )
    {
        int lo = -1, hi = -1, count = 0;

        for( const PNS::BRAID_RIVER::RUN& r : plan.Runs() )
        {
            if( r.m_s0 <= s && s <= r.m_s1 )
            {
                count++;
                lo = lo < 0 ? r.m_lane : std::min( lo, r.m_lane );
                hi = std::max( hi, r.m_lane );
            }
        }

        const double w = build.WidthAt( s );
        widest = std::max( widest, w );
        mostLanes = std::max( mostLanes, lo < 0 ? 0 : hi - lo + 1 );
        mostNets = std::max( mostNets, count );
        profile.push_back( { { "s_mm", mm( s ) }, { "nets", count },
                             { "lanes", lo < 0 ? 0 : hi - lo + 1 }, { "width_mm", mm( w ) } } );
    }

    json problems = json::array();

    for( const BUILD::PROBLEM& p : build.Problems() )
    {
        problems.push_back( { { "kind", p.m_kind },
                              { "net", p.m_net > 0 ? netName( p.m_net ) : std::string() },
                              { "at", pt( p.m_at ) }, { "words", p.m_words } } );
    }

    int greedy = plan.GreedyVias();

    aResult["plan"] = plan.Text();
    aResult["summary"] = {
        { "signal_nets", (int) signalNets.size() },
        { "river_nets", riverNets },
        { "river_nets_connected", riverConnected },
        { "nets_connected", allConnected },
        { "by_status", status },
        { "lanes", plan.Width() },
        { "density", plan.Density() },
        { "density_with_reuse_gap", plan.GappedDensity() },
        { "most_lanes_in_use", mostLanes },
        { "widest_mm", mm( widest ) },
        { "least_width_mm", mm( plan.Density() * build.Pitch() ) },
        { "pitch_mm", mm( build.Pitch() ) },
        { "corner_radius_mm", mm( build.CornerRadius() ) },
        { "length_mm", mm( build.Length() ) },
        { "planned_vias", plan.ViaCount() },
        { "greedy_vias", greedy },
        { "vias", vias },
        { "dives", plan.DiveCount() },
        { "unresolved", plan.UnresolvedCount() },
        { "tracks", tracks },
        { "arcs", arcs },
        { "pieces", byWhat },
        { "build_ms", ms } };
    aResult["problems"] = problems;
    aResult["nets"] = nets;
    aResult["profile"] = profile;
    return true;
}

} // namespace BRAID_RIVER_DRIVE

#endif // BRAID_RIVER_DRIVE_H
