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
#include <router/pns_router.h>
#include <router/pns_node.h>
#include <router/pns_segment.h>
#include <router/pns_via.h>
#include <router/pns_hole.h>
#include <router/pns_solid.h>
#include <pcb_shape.h>
#include <zone.h>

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


/// What a probe met, in words.
inline std::string describe( const PNS::ITEM* aItem )
{
    if( !aItem )
        return "something";

    const PNS::ITEM* owner = aItem;
    std::string      prefix;

    if( aItem->OfKind( PNS::ITEM::HOLE_T ) )
    {
        prefix = "the hole of ";

        if( const PNS::ITEM* pv = aItem->ParentPadVia() )
            owner = pv;
    }

    const BOARD_ITEM* parent = owner->Parent();
    auto netOf = []( const BOARD_CONNECTED_ITEM* aC )
    {
        return aC->GetNetCode() > 0 ? " (" + std::string( aC->GetNetname().ToUTF8() ) + ")"
                                    : std::string( " (no net)" );
    };

    if( !parent )
        return prefix + ( owner->OfKind( PNS::ITEM::HOLE_T ) ? "a hole" : "an item" );

    if( const PAD* pad = dynamic_cast<const PAD*>( parent ) )
    {
        const FOOTPRINT* fp = pad->GetParentFootprint();
        return prefix + "pad " + ( fp ? std::string( fp->GetReference().ToUTF8() ) : "?" ) + "."
               + std::string( pad->GetNumber().ToUTF8() ) + netOf( pad );
    }

    if( const PCB_VIA* v = dynamic_cast<const PCB_VIA*>( parent ) )
        return prefix + "a via" + netOf( v );

    if( const PCB_TRACK* t = dynamic_cast<const PCB_TRACK*>( parent ) )
        return "a track" + netOf( t );

    if( const ZONE* z = dynamic_cast<const ZONE*>( parent ) )
        return z->GetIsRuleArea() ? "a keepout" : "a zone" + netOf( z );

    if( const PCB_SHAPE* g = dynamic_cast<const PCB_SHAPE*>( parent ) )
    {
        if( g->GetLayer() == Edge_Cuts )
            return "the board edge";

        return "a drawing on " + std::string( g->GetLayerName().ToUTF8() );
    }

    return prefix + std::string( parent->GetClass().ToUTF8() );
}


/**
 * Build the river aJob["river"] describes on aBoard and add its copper.  aMade gets every item
 * added (for the DRC's "accepted_copper").  The result has the plan, the measures, and why
 * not when it did not build.
 */
inline bool Run( BOARD* aBoard, const json& aRiver, json& aResult, std::set<const PCB_TRACK*>& aMade,
                 std::string& aWhy, PNS::ROUTER* aRouter = nullptr )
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

    // Power nets riding the river: "power": ["+5V", "GND"], each as wide as its net class's
    // track ("power_width" mm overrides), taps at every pad
    if( aRiver.contains( "power" ) )
    {
        const double over = aRiver.value( "power_width", 0.0 );

        for( const json& n : aRiver["power"] )
        {
            NETINFO_ITEM* ni = aBoard->FindNet( wxString::FromUTF8( n.get<std::string>() ) );

            if( !ni )
                continue;

            int w = over > 0 ? pcbIUScale.mmToIU( over ) : 0;

            if( !w )
            {
                NETCLASS* cls = ni->GetNetClass();
                w = cls && cls->HasTrackWidth() ? cls->GetTrackWidth() : nc->GetTrackWidth();
            }

            params.m_netWidth[ni->GetNetCode()] = w;
            exclude.erase( n.get<std::string>() );

            if( !only.empty() )
                only.insert( n.get<std::string>() );
        }
    }
    // A size in mm, or the default when absent (0 asks for 0 where 0 means something: a
    // local_length of 0 takes every net into the river, an end_room of 0 none)
    auto mmOr = [&]( const char* aKey, int aDefault ) -> int
    {
        if( !aRiver.contains( aKey ) )
            return aDefault;

        const double v = aRiver.value( aKey, 0.0 );
        return v >= 0 ? pcbIUScale.mmToIU( v ) : aDefault;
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
    params.m_holeToHole = mmOr( "hole_to_hole",
                                std::max( aBoard->GetDesignSettings().m_HoleToHoleMin, 1 ) );
    params.m_rounds = aRiver.value( "rounds", params.m_rounds );
    params.m_fanRoom = aRiver.value( "fan_room", true );
    params.m_drawDirty = aRiver.value( "draw_dirty", false );
    params.m_laneProbe = aRiver.value( "lane_probe", true );
    params.m_detours = aRiver.value( "detours", true );
    params.m_orders = aRiver.value( "orders", params.m_orders );
    params.m_bank = aRiver.value( "bank", false );

    if( params.m_bank )
    {
        // Banks only: the knobs the four rules do not need are off unless asked for
        params.m_detours = aRiver.value( "detours", false );
        params.m_orders = aRiver.value( "orders", 1 );
        params.m_fanRoom = false;
        params.m_localLength = mmOr( "local_length", 0 );
    }
    params.m_maxExtraLanes = aRiver.value( "max_extra_lanes", params.m_maxExtraLanes );

    params.m_netName =
            [aBoard]( int aCode )
            {
                NETINFO_ITEM* n = aBoard->FindNet( aCode );
                return n ? std::string( n->GetNetname().ToUTF8() ) : "net " + std::to_string( aCode );
            };

    // ---- The board's probes, as the braid placer's: the live world, every copper but the
    // net's own, the rule resolver's clearances.  Off with "probes": false
    PNS::NODE*         world = aRouter ? aRouter->GetWorld() : nullptr;
    PNS::ROUTER_IFACE* iface = aRouter ? aRouter->GetInterface() : nullptr;
    const bool         probes = world && iface && aRiver.value( "probes", true );

    if( probes )
    {
        const int frontL = iface->GetPNSLayerFromBoardLayer( F_Cu );
        const int backL = iface->GetPNSLayerFromBoardLayer( B_Cu );
        const int width = params.m_trackWidth + 2 * params.m_margin;
        int       widest = params.m_trackWidth;

        for( const auto& [code, w] : params.m_netWidth )
            widest = std::max( widest, w );

        const std::map<int, int> netWidth = params.m_netWidth;
        const int                margin2 = 2 * params.m_margin;
        const int viaD = params.m_viaDiameter + 2 * params.m_margin;
        const int viaDrill = params.m_viaDrill;

        PNS::COLLISION_SEARCH_OPTIONS opts;
        opts.m_limitCount = 1;

        params.m_trackBlocked =
                [=]( const SEG& aSeg, int aLayer, int aNet, std::string* aWhat )
                {
                    PNS::SEGMENT probe( aSeg, aNet > 0 ? aBoard->FindNet( aNet ) : nullptr );
                    auto         nw = netWidth.find( aNet );
                    probe.SetWidth( aNet <= 0 ? widest + margin2
                                              : nw != netWidth.end() ? nw->second + margin2 : width );
                    probe.SetLayer( aLayer == 0 ? frontL : backL );
                    auto hit = aRouter->GetWorld()->CheckColliding( &probe, opts );

                    if( hit && aWhat )
                        *aWhat = describe( hit->m_item );

                    return hit.has_value();
                };

        params.m_viaBlocked =
                [=]( const VECTOR2I& aPos, int aNet, std::string* aWhat )
                {
                    PNS::VIA probe( aPos, PNS_LAYER_RANGE( frontL, backL ), viaD, viaDrill,
                                    aNet > 0 ? aBoard->FindNet( aNet ) : nullptr, VIATYPE::THROUGH );
                    auto hit = aRouter->GetWorld()->CheckColliding( &probe, opts );

                    if( hit && aWhat )
                        *aWhat = describe( hit->m_item );

                    return hit.has_value();
                };
    }

    aResult["probes"] = probes;

    // ---- The board's pads (again after pin swaps)
    std::vector<BUILD::PAD> pads;
    std::vector<PAD*>       padOf;
    std::set<int>           signalNets;

    // Nets the board has connected already (an earlier river's) are not the river's
    const bool skipConnected = aRiver.value( "skip_connected", true );
    std::set<int> already;

    if( skipConnected )
    {
        aBoard->BuildConnectivity();
        std::shared_ptr<CONNECTIVITY_DATA> conn0 = aBoard->GetConnectivity();

        for( NETINFO_ITEM* ni : aBoard->GetNetInfo() )
        {
            if( ni->GetNetCode() <= 0 )
                continue;

            RN_NET* rn = conn0->GetRatsnestForNet( ni->GetNetCode() );
            bool    done = rn != nullptr;
            int     pads0 = 0;

            for( FOOTPRINT* fp : aBoard->Footprints() )
            {
                for( PAD* pad : fp->Pads() )
                    pads0 += pad->GetNetCode() == ni->GetNetCode();
            }

            if( rn )
            {
                for( const CN_EDGE& e : rn->GetUnsortedEdges() )
                {
                    if( e.IsVisible() )
                        done = false;
                }
            }

            if( done && pads0 >= 2 )
                already.insert( ni->GetNetCode() );
        }
    }

    auto collect =
            [&]()
            {
                std::map<int, int> padCount;

                pads.clear();
                padOf.clear();
                signalNets.clear();

                for( FOOTPRINT* fp : aBoard->Footprints() )
                {
                    const std::string ref = std::string( fp->GetReference().ToUTF8() );

                    for( PAD* pad : fp->Pads() )
                    {
                        if( pad->GetAttribute() == PAD_ATTRIB::NPTH || pad->GetNetCode() <= 0 )
                            continue;

                        const std::string name = std::string( pad->GetNetname().ToUTF8() );

                        if( exclude.count( name ) || ( !only.empty() && !only.count( name ) )
                            || already.count( pad->GetNetCode() ) )
                        {
                            continue;
                        }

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
            };

    collect();

    if( aRiver.contains( "leave_out" ) )
    {
        for( const json& n : aRiver["leave_out"] )
        {
            if( NETINFO_ITEM* ni = aBoard->FindNet( wxString::FromUTF8( n.get<std::string>() ) ) )
                params.m_exclude.insert( ni->GetNetCode() );
        }
    }

    CLOCK::time_point      t0 = CLOCK::now();
    std::unique_ptr<BUILD> made = std::make_unique<BUILD>( spine, pads, params );
    double                 ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

    aResult["build_ms"] = ms;

    if( !made->IsValid() || !made->Plan() )
    {
        aWhy = "the river did not build (no nets, or no spine)";
        return false;
    }

    // ---- Pin-swap advice: {"swaps": {"parts": ["J1", "J2"], "free": {"U1": ["3", "4"]},
    // "steps": 10, "apply": 0}}.  The parts' pads swap among themselves (a connector's: any
    // two; "free" lists a part's equivalent pins, or "all"); "apply": the first so many of the
    // sequence are made on the board (the pads' nets exchanged) and the river built again
    if( aRiver.contains( "swaps" ) )
    {
        const json&              sw = aRiver["swaps"];
        std::vector<std::string> parts;

        if( sw.contains( "parts" ) )
            parts = sw["parts"].get<std::vector<std::string>>();
        else
            parts = { startRef, endRef };

        std::vector<std::vector<int>> groups;

        auto groupOf =
                [&]( const std::string& aRef, const std::set<std::string>* aPins )
                {
                    std::vector<int> g;

                    for( const BUILD::PAD& p : pads )
                    {
                        const std::string pref = p.m_name.substr( 0, p.m_name.find( '.' ) );
                        const std::string pin = p.m_name.substr( p.m_name.find( '.' ) + 1 );

                        if( pref == aRef && ( !aPins || aPins->count( pin ) ) )
                            g.push_back( p.m_id );
                    }

                    if( g.size() >= 2 )
                        groups.push_back( g );
                };

        for( const std::string& ref : parts )
        {
            if( !ref.empty() )
                groupOf( ref, nullptr );
        }

        if( sw.contains( "free" ) )
        {
            for( const auto& [ref, pins] : sw["free"].items() )
            {
                if( pins.is_string() )
                {
                    groupOf( ref, nullptr );
                    continue;
                }

                std::set<std::string> set;

                for( const json& pin : pins )
                    set.insert( pin.is_string() ? pin.get<std::string>() : std::to_string( pin.get<int>() ) );

                groupOf( ref, &set );
            }
        }

        const int steps = sw.value( "steps", 10 );
        auto      text = [&]( const BUILD::SWAP& w )
        {
            return json{ { "pads", json::array( { pads[w.m_padA].m_name, pads[w.m_padB].m_name } ) },
                         { "nets", json::array( { params.m_netName( w.m_netA ), params.m_netName( w.m_netB ) } ) },
                         { "vias_before", w.m_before },
                         { "vias_after", w.m_after },
                         { "saved", w.m_before - w.m_after } };
        };

        t0 = CLOCK::now();
        std::vector<BUILD::SWAP> ranked = made->SwapAdvice( groups, false, steps );
        std::vector<BUILD::SWAP> sequence = made->SwapAdvice( groups, true, steps );
        json                     advice = { { "planned_vias", made->Plan()->ViaCount() },
                                            { "ranked", json::array() },
                                            { "sequence", json::array() } };

        for( const BUILD::SWAP& w : ranked )
            advice["ranked"].push_back( text( w ) );

        for( const BUILD::SWAP& w : sequence )
            advice["sequence"].push_back( text( w ) );

        advice["ms"] = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();

        const int apply = std::min( (int) sequence.size(), sw.value( "apply", 0 ) );

        if( apply > 0 )
        {
            // The river as it was, for the comparison
            int before = 0, viasBefore = 0;

            for( const BUILD::NET_RESULT& r : made->Nets() )
                before += r.m_status == "river" || r.m_status == "crossing";

            viasBefore = made->ViaCount();
            advice["before"] = { { "nets_drawn", before }, { "vias", viasBefore },
                                 { "planned_vias", made->Plan()->ViaCount() },
                                 { "plan", made->Plan()->Text() } };

            json applied = json::array();

            for( int k = 0; k < apply; k++ )
            {
                PAD*          a = padOf[sequence[k].m_padA];
                PAD*          b = padOf[sequence[k].m_padB];
                NETINFO_ITEM* na = a->GetNet();
                NETINFO_ITEM* nb = b->GetNet();

                a->SetNet( nb );
                b->SetNet( na );
                applied.push_back( { { "pad", pads[sequence[k].m_padA].m_name }, { "net", std::string( nb->GetNetname().ToUTF8() ) } } );
                applied.push_back( { { "pad", pads[sequence[k].m_padB].m_name }, { "net", std::string( na->GetNetname().ToUTF8() ) } } );
            }

            advice["applied"] = applied;

            aBoard->BuildConnectivity();

            if( aRouter )
                aRouter->SyncWorld();

            collect();
            t0 = CLOCK::now();
            made = std::make_unique<BUILD>( spine, pads, params );
            ms = std::chrono::duration<double, std::milli>( CLOCK::now() - t0 ).count();
            aResult["build_ms"] = ms;

            if( !made->IsValid() || !made->Plan() )
            {
                aWhy = "the river did not build after the pin swaps";
                return false;
            }
        }

        aResult["swap_advice"] = advice;
    }

    const BUILD& build = *made;

    const PNS::BRAID_RIVER& plan = *build.Plan();
    auto netName = [&]( int aCode ) { return std::string( aBoard->FindNet( aCode )->GetNetname().ToUTF8() ); };

    // ---- Commit the copper
    int tracks = 0, arcs = 0, vias = 0;
    std::map<std::string, int> byWhat;

    for( const BUILD::NET_RESULT& r : build.Nets() )
    {
        NETINFO_ITEM* net = aBoard->FindNet( r.m_net );
        auto          nwIt = params.m_netWidth.find( r.m_net );
        const int     trackW = nwIt != params.m_netWidth.end() ? nwIt->second : params.m_trackWidth;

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
                t->SetWidth( trackW );
                t->SetLayer( layer );
                t->SetNet( net );
                aBoard->Add( t, ADD_MODE::APPEND, true );
                aMade.insert( t );
                tracks++;
            }

            for( size_t k = 0; k < line.ArcCount(); k++ )
            {
                PCB_ARC* a = new PCB_ARC( aBoard, &line.Arc( k ) );
                a->SetWidth( trackW );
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

        if( !r.m_why.empty() )
            j["why"] = r.m_why;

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
    int    narrowest = -1, askedThere = 0, mostShort = 0;
    double narrowestAt = 0.0;

    for( double s = 0.0; s <= build.Length(); s += 1e6 )
    {
        int lo = -1, hi = -1, count = 0;

        for( const PNS::BRAID_RIVER::RUN& r : plan.Runs() )
        {
            if( r.m_lane >= 0 && r.m_s0 <= s && s <= r.m_s1 )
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

        // Against what the board leaves: the nets the plan asked for here (drawn or not)
        int asked = 0;

        for( const PNS::BRAID_RIVER::RUN& r : plan.Runs() )
            asked += r.m_s0 <= s && s <= r.m_s1;

        const int room = build.RoomAt( s );

        if( room >= 0 && ( narrowest < 0 || room < narrowest ) )
        {
            narrowest = room;
            narrowestAt = s;
            askedThere = asked;
        }

        if( room >= 0 )
            mostShort = std::max( mostShort, asked - room );

        profile.push_back( { { "s_mm", mm( s ) }, { "nets", count }, { "nets_planned", asked },
                             { "room_lanes", room },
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
        { "unplaced", plan.UnplacedCount() },
        { "room", { { "narrowest_lanes", narrowest }, { "at_s_mm", mm( narrowestAt ) },
                    { "at", pt( VECTOR2I( build.PointAt( narrowestAt ) ) ) },
                    { "nets_planned_there", askedThere },
                    { "most_short", mostShort } } },
        { "tracks", tracks },
        { "arcs", arcs },
        { "pieces", byWhat },
        { "build_ms", ms },
        { "rounds", build.Rounds() },
        { "best_round", build.BestRound() },
        { "fan_s_mm", json::array( { mm( build.FanS0() ), mm( build.FanS1() ) } ) } };
    aResult["problems"] = problems;
    aResult["nets"] = nets;
    aResult["profile"] = profile;
    return true;
}

} // namespace BRAID_RIVER_DRIVE

#endif // BRAID_RIVER_DRIVE_H
