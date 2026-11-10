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

#include "pcb_braid.h"

#include <algorithm>
#include <sstream>

#include <nlohmann/json.hpp>

#include <board.h>
#include <board_commit.h>
#include <footprint.h>
#include <generators_mgr.h>
#include <netinfo.h>
#include <pad.h>
#include <pcb_base_edit_frame.h>
#include <pcb_track.h>
#include <properties/property.h>
#include <properties/property_mgr.h>
#include <settings/json_settings_internals.h>
#include <tool/tool_manager.h>
#include <tools/generator_tool.h>
#include <widgets/msgpanel.h>

#include <router/braid_settings.h>
#include <router/pns_braid_bundle.h>
#include <router/pns_kicad_iface.h>
#include <router/pns_node.h>
#include <router/pns_router.h>
#include <router/pns_sizes_settings.h>
#include <router/pns_via.h>


const wxString PCB_BRAID::DISPLAY_NAME = _HKI( "Braid" );
const wxString PCB_BRAID::GENERATOR_TYPE = wxS( "braid" );
const wxString PCB_BRAID::FILE_PROPERTY = wxS( "kicad_braid" );


using json = nlohmann::json;


namespace
{

std::string utf8( const wxString& aText )
{
    return std::string( aText.ToUTF8() );
}


wxString fromUtf8( const json& aValue )
{
    return aValue.is_string() ? wxString::FromUTF8( aValue.get<std::string>() ) : wxString();
}


wxString netName( PNS::NET_HANDLE aNet )
{
    return aNet ? static_cast<NETINFO_ITEM*>( aNet )->GetNetname() : wxString();
}


json pointJson( const VECTOR2I& aP )
{
    return json::array( { aP.x, aP.y } );
}


VECTOR2I jsonPoint( const json& aJson )
{
    return VECTOR2I( aJson.at( 0 ).get<int>(), aJson.at( 1 ).get<int>() );
}


std::string layerName( PCB_LAYER_ID aLayer )
{
    return utf8( LSET::Name( aLayer ) );
}


PCB_LAYER_ID layerFromName( const json& aJson, PCB_LAYER_ID aDefault )
{
    if( !aJson.is_string() )
        return aDefault;

    wxString name = wxString::FromUTF8( aJson.get<std::string>() );
    int      layer = LSET::NameToLayer( name );

    return layer < 0 ? aDefault : static_cast<PCB_LAYER_ID>( layer );
}


const char* viaTypeName( VIATYPE aType )
{
    switch( aType )
    {
    case VIATYPE::BLIND:    return "blind";
    case VIATYPE::BURIED:   return "buried";
    case VIATYPE::MICROVIA: return "micro";
    default:                return "through";
    }
}


VIATYPE viaTypeFromName( const std::string& aName )
{
    if( aName == "blind" )
        return VIATYPE::BLIND;

    if( aName == "buried" )
        return VIATYPE::BURIED;

    if( aName == "micro" )
        return VIATYPE::MICROVIA;

    return VIATYPE::THROUGH;
}


json padJson( const PCB_BRAID::PAD_REF& aRef )
{
    return { { "uuid", utf8( aRef.m_pad.AsString() ) },
             { "fp", utf8( aRef.m_footprint.AsString() ) },
             { "ref", utf8( aRef.m_reference ) },
             { "num", utf8( aRef.m_number ) },
             { "net", utf8( aRef.m_net ) },
             { "at", pointJson( aRef.m_pos ) } };
}


PCB_BRAID::PAD_REF jsonPad( const json& aJson )
{
    PCB_BRAID::PAD_REF ref;
    ref.m_pad = KIID( fromUtf8( aJson.value( "uuid", json() ) ) );
    ref.m_footprint = KIID( fromUtf8( aJson.value( "fp", json() ) ) );
    ref.m_reference = fromUtf8( aJson.value( "ref", json() ) );
    ref.m_number = fromUtf8( aJson.value( "num", json() ) );
    ref.m_net = fromUtf8( aJson.value( "net", json() ) );

    if( aJson.contains( "at" ) )
        ref.m_pos = jsonPoint( aJson["at"] );

    return ref;
}


json namesJson( const std::vector<wxString>& aNames )
{
    json list = json::array();

    for( const wxString& name : aNames )
        list.push_back( utf8( name ) );

    return list;
}


std::vector<wxString> jsonNames( const json& aJson )
{
    std::vector<wxString> names;

    if( aJson.is_array() )
    {
        for( const json& name : aJson )
            names.push_back( fromUtf8( name ) );
    }

    return names;
}


/// The nets of aPlacer's bundle reaching both their pads.
std::vector<wxString> connectedNames( const PNS::BRAID_PLACER& aPlacer )
{
    std::vector<wxString> names;

    if( !aPlacer.Bundle() )
        return names;

    for( const PNS::BRAID_BUNDLE::RUN& run : aPlacer.Bundle()->Runs() )
    {
        if( run.m_startFan != PNS::BRAID_BUNDLE::FAN_HOW::NONE
            && run.m_endFan != PNS::BRAID_BUNDLE::FAN_HOW::NONE
            && run.m_net >= 0 && run.m_net < (int) aPlacer.BundleNets().size() )
        {
            names.push_back( netName( aPlacer.BundleNets()[run.m_net] ) );
        }
    }

    std::sort( names.begin(), names.end() );
    return names;
}

} // namespace


PCB_BRAID::PCB_BRAID( BOARD_ITEM* aParent ) :
        PCB_GENERATOR( aParent, F_Cu )
{
    m_generatorType = GENERATOR_TYPE;
    m_name = DISPLAY_NAME;
}


wxString PCB_BRAID::GetItemDescription( UNITS_PROVIDER* aUnitsProvider, bool aFull ) const
{
    if( NeedsAttention() )
        return wxString::Format( _( "Braid %s (needs attention)" ), GetName() );

    return wxString::Format( _( "Braid %s" ), GetName() );
}


wxString PCB_BRAID::GetStatusText() const
{
    if( NeedsAttention() )
        return wxString::Format( _( "Needs attention: %s" ), m_attention );

    return _( "OK" );
}


void PCB_BRAID::transformSpine( const std::function<void( VECTOR2I& )>& aTransform )
{
    for( VECTOR2I& p : m_edits.m_spine )
        aTransform( p );

    for( std::pair<VECTOR2I, int>& d : m_edits.m_detours )
        aTransform( d.first );

    // The copper no longer meets the pads it was built for: the next check builds it again
    m_builtSignature.clear();
    m_triedSignature.clear();
}


std::vector<int> PCB_BRAID::ViewGetLayers() const
{
    std::vector<int> layers = { LAYER_ANCHOR };
    LSET             copper = ( PCB_GROUP::GetLayerSet() | LSET( { m_front } ) ) & LSET::AllCuMask();

    if( const BOARD* board = GetBoard() )
        copper &= board->GetEnabledLayers();

    for( PCB_LAYER_ID layer : copper.Seq() )
        layers.push_back( layer );

    return layers;
}


bool PCB_BRAID::HitTest( const VECTOR2I& aPosition, int aAccuracy ) const
{
    for( BOARD_ITEM* item : GetBoardItems() )
    {
        if( item->HitTest( aPosition, aAccuracy ) )
            return true;
    }

    return false;
}


bool PCB_BRAID::HitTest( const BOX2I& aRect, bool aContained, int aAccuracy ) const
{
    bool anyItems = false;

    for( BOARD_ITEM* item : GetBoardItems() )
    {
        anyItems = true;

        if( aContained )
        {
            if( !item->HitTest( aRect, true, aAccuracy ) )
                return false;
        }
        else if( item->HitTest( aRect, false, aAccuracy ) )
        {
            return true;
        }
    }

    return anyItems && aContained;
}


bool PCB_BRAID::HitTest( const SHAPE_LINE_CHAIN& aPoly, bool aContained ) const
{
    bool anyItems = false;

    for( BOARD_ITEM* item : GetBoardItems() )
    {
        anyItems = true;

        if( aContained )
        {
            if( !item->HitTest( aPoly, true ) )
                return false;
        }
        else if( item->HitTest( aPoly, false ) )
        {
            return true;
        }
    }

    return anyItems && aContained;
}


void PCB_BRAID::Move( const VECTOR2I& aMoveVector )
{
    transformSpine( [&]( VECTOR2I& p ) { p += aMoveVector; } );
    PCB_GENERATOR::Move( aMoveVector );
}


void PCB_BRAID::Rotate( const VECTOR2I& aRotCentre, const EDA_ANGLE& aAngle )
{
    transformSpine( [&]( VECTOR2I& p ) { RotatePoint( p, aRotCentre, aAngle ); } );
    PCB_GENERATOR::Rotate( aRotCentre, aAngle );
}


void PCB_BRAID::Flip( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection )
{
    transformSpine(
            [&]( VECTOR2I& p )
            {
                if( aFlipDirection == FLIP_DIRECTION::TOP_BOTTOM )
                    MIRROR( p.y, aCentre.y );
                else
                    MIRROR( p.x, aCentre.x );
            } );

    m_front = GetFlippedLayer( m_front );
    m_other = GetFlippedLayer( m_other );

    if( m_otherChosen )
        m_otherChosen = GetFlippedLayer( *m_otherChosen );

    PCB_GENERATOR::Flip( aCentre, aFlipDirection );
}


void PCB_BRAID::Mirror( const VECTOR2I& aCentre, FLIP_DIRECTION aFlipDirection )
{
    transformSpine(
            [&]( VECTOR2I& p )
            {
                if( aFlipDirection == FLIP_DIRECTION::TOP_BOTTOM )
                    MIRROR( p.y, aCentre.y );
                else
                    MIRROR( p.x, aCentre.x );
            } );

    PCB_GENERATOR::Mirror( aCentre, aFlipDirection );
}


// ---- The definition ----


PCB_BRAID::PAD_REF PCB_BRAID::MakePadRef( const PAD* aPad )
{
    PAD_REF ref;

    if( !aPad )
        return ref;

    ref.m_pad = aPad->m_Uuid;
    ref.m_number = aPad->GetNumber();
    ref.m_net = aPad->GetNetname();
    ref.m_pos = aPad->GetPosition();

    if( const FOOTPRINT* fp = aPad->GetParentFootprint() )
    {
        ref.m_footprint = fp->m_Uuid;
        ref.m_reference = fp->GetReference();
    }

    return ref;
}


PAD* PCB_BRAID::FindPad( BOARD* aBoard, const PAD_REF& aRef )
{
    if( !aBoard )
        return nullptr;

    if( BOARD_ITEM* item = aBoard->ResolveItem( aRef.m_pad, true ) )
    {
        if( item->Type() == PCB_PAD_T )
            return static_cast<PAD*>( item );
    }

    // The pad's UUID is gone (its footprint replaced): its footprint, then its number in it
    FOOTPRINT* footprint = nullptr;

    for( FOOTPRINT* fp : aBoard->Footprints() )
    {
        if( fp->m_Uuid == aRef.m_footprint )
        {
            footprint = fp;
            break;
        }
    }

    if( !footprint && !aRef.m_reference.IsEmpty() )
        footprint = aBoard->FindFootprintByReference( aRef.m_reference );

    if( !footprint )
        return nullptr;

    PAD*   best = nullptr;
    double bestDist = 0.0;

    for( PAD* pad : footprint->Pads() )
    {
        if( pad->GetNumber() != aRef.m_number )
            continue;

        double dist = ( pad->GetPosition() - aRef.m_pos ).EuclideanNorm();

        if( !best || dist < bestDist )
        {
            best = pad;
            bestDist = dist;
        }
    }

    return best;
}


std::vector<PAD*> PCB_BRAID::FindStartPads( BOARD* aBoard, int* aMissing ) const
{
    std::vector<PAD*> pads;
    int               missing = 0;

    for( const PAD_REF& ref : m_startPads )
    {
        if( PAD* pad = FindPad( aBoard, ref ) )
            pads.push_back( pad );
        else
            missing++;
    }

    if( aMissing )
        *aMissing = missing;

    return pads;
}


void PCB_BRAID::TakeFrom( const PNS::BRAID_PLACER& aPlacer, PNS_KICAD_IFACE_BASE& aIface,
                          BOARD* aBoard )
{
    m_startPads.clear();

    for( PNS::ITEM* item : aPlacer.BundlePadItems() )
    {
        if( item && item->Parent() && item->Parent()->Type() == PCB_PAD_T )
            m_startPads.push_back( MakePadRef( static_cast<PAD*>( item->Parent() ) ) );
    }

    const PNS::BRAID_PLACER::LAYERS& layers = aPlacer.BundleLayers();

    m_front = aIface.GetBoardLayerFromPNSLayer( layers.m_front );
    m_other = aIface.GetBoardLayerFromPNSLayer( layers.m_other );
    m_viaType = layers.m_viaType;
    m_otherChosen.reset();

    if( std::optional<int> chosen = aPlacer.ChosenOtherLayer() )
        m_otherChosen = aIface.GetBoardLayerFromPNSLayer( *chosen );

    // The panel's values, as the project keeps them
    BRAID_SETTINGS settings( nullptr );
    settings.TakeFrom( aPlacer );
    settings.Store();
    m_settings = static_cast<const json&>( *settings.Internals() ).dump();

    const PNS::BRAID_PLACER::EDITS edits = aPlacer.Edits();

    m_edits = EDITS();
    m_edits.m_spine = edits.m_spine;
    m_edits.m_nudges = edits.m_nudges;
    m_edits.m_layerChange = edits.m_layerChange;

    if( edits.m_groups )
    {
        std::vector<std::vector<wxString>> groups;

        for( const std::vector<PNS::NET_HANDLE>& group : *edits.m_groups )
        {
            groups.emplace_back();

            for( PNS::NET_HANDLE net : group )
                groups.back().push_back( netName( net ) );
        }

        m_edits.m_groups = groups;
    }

    for( const auto& [net, s] : edits.m_peelNudges )
        m_edits.m_peelNudges[netName( net )] = s;

    for( PNS::NET_HANDLE net : edits.m_peelToEnd )
        m_edits.m_peelToEnd.insert( netName( net ) );

    for( const PNS::BRAID_BUNDLE::PARAMS::DETOUR_HINT& hint : edits.m_detourHints )
        m_edits.m_detours.emplace_back( hint.m_at, hint.m_side );

    // What was built
    m_builtNets.clear();

    for( PNS::NET_HANDLE net : aPlacer.BundleNets() )
        m_builtNets.push_back( netName( net ) );

    m_connectedNets = connectedNames( aPlacer );
    m_dests.clear();

    for( const PNS::BRAID_PLACER::DESTINATION& dest : aPlacer.Destinations() )
    {
        if( dest.m_pad && dest.m_pad->Parent() && dest.m_pad->Parent()->Type() == PCB_PAD_T )
            m_dests.push_back( MakePadRef( static_cast<PAD*>( dest.m_pad->Parent() ) ) );
    }

    SetLayer( m_front );

    if( !m_edits.m_spine.empty() )
        m_origin = m_edits.m_spine.front();

    m_attention.Clear();
    m_triedSignature.clear();
    m_builtSignature = PadSignature( aBoard );
}


json PCB_BRAID::Settings() const
{
    json settings = json::parse( m_settings.empty() ? std::string( "{}" ) : m_settings, nullptr,
                                 false );

    return settings.is_discarded() ? json::object() : settings;
}


void PCB_BRAID::ApplySettingsTo( PNS::BRAID_PLACER& aPlacer ) const
{
    BRAID_SETTINGS settings( nullptr );

    static_cast<json&>( *settings.Internals() ).update( Settings() );
    settings.Load();
    settings.ApplyTo( aPlacer );
}


PNS::BRAID_PLACER::EDITS PCB_BRAID::Edits( BOARD* aBoard, PNS_KICAD_IFACE_BASE& aIface,
                                           const std::vector<PNS::ITEM*>& aStartPads ) const
{
    // The nets the bundle has now, by name
    std::map<wxString, PNS::NET_HANDLE> nets;

    for( PNS::ITEM* item : aStartPads )
    {
        if( item && item->Net() )
            nets[netName( item->Net() )] = item->Net();
    }

    auto net =
            [&]( const wxString& aName ) -> PNS::NET_HANDLE
            {
                auto it = nets.find( aName );
                return it == nets.end() ? nullptr : it->second;
            };

    PNS::BRAID_PLACER::EDITS edits;
    edits.m_spine = m_edits.m_spine;
    edits.m_nudges = m_edits.m_nudges;
    edits.m_layerChange = m_edits.m_layerChange;

    if( m_otherChosen )
        edits.m_other = aIface.GetPNSLayerFromBoardLayer( *m_otherChosen );

    if( m_edits.m_groups )
    {
        std::vector<std::vector<PNS::NET_HANDLE>> groups;
        bool                                      whole = true;

        for( const std::vector<wxString>& group : *m_edits.m_groups )
        {
            groups.emplace_back();

            for( const wxString& name : group )
            {
                if( PNS::NET_HANDLE handle = net( name ) )
                    groups.back().push_back( handle );
                else
                    whole = false;
            }
        }

        // A group naming a net the bundle no longer has: the plan goes automatic
        if( whole )
            edits.m_groups = groups;
    }

    for( const auto& [name, s] : m_edits.m_peelNudges )
    {
        if( PNS::NET_HANDLE handle = net( name ) )
            edits.m_peelNudges[handle] = s;
    }

    for( const wxString& name : m_edits.m_peelToEnd )
    {
        if( PNS::NET_HANDLE handle = net( name ) )
            edits.m_peelToEnd.insert( handle );
    }

    for( const auto& [at, side] : m_edits.m_detours )
        edits.m_detourHints.push_back( { at, side } );

    return edits;
}


// ---- Building again ----


std::vector<BOARD_ITEM*> PCB_BRAID::Copper() const
{
    std::vector<BOARD_ITEM*> items;

    for( EDA_ITEM* item : m_items )
    {
        if( item->Type() == PCB_TRACE_T || item->Type() == PCB_ARC_T || item->Type() == PCB_VIA_T )
            items.push_back( static_cast<BOARD_ITEM*>( item ) );
    }

    return items;
}


void PCB_BRAID::TakeOutOfWorld( PNS::NODE* aWorld ) const
{
    if( !aWorld )
        return;

    // Where the copper ends: the world puts virtual vias at the joints of locked copper (a
    // generator's members are locked to the router while it is not being edited)
    std::map<PNS::NET_HANDLE, std::set<VECTOR2I>> ends;

    for( BOARD_ITEM* item : Copper() )
    {
        PNS::ITEM* pnsItem = aWorld->FindItemByParent( item );

        if( !pnsItem )
            continue;

        for( int i = 0; i < pnsItem->AnchorCount(); i++ )
            ends[pnsItem->Net()].insert( pnsItem->Anchor( i ) );

        aWorld->Remove( pnsItem );
    }

    for( const auto& [net, points] : ends )
    {
        std::set<PNS::ITEM*> vias;
        aWorld->AllItemsInNet( net, vias, PNS::ITEM::VIA_T );

        for( PNS::ITEM* via : vias )
        {
            if( via->IsVirtual() && points.count( static_cast<PNS::VIA*>( via )->Pos() ) )
                aWorld->Remove( via );
        }
    }
}


std::string PCB_BRAID::CopperDigest( const std::vector<BOARD_ITEM*>& aItems )
{
    std::vector<std::string> lines;

    for( const BOARD_ITEM* item : aItems )
    {
        std::ostringstream line;

        if( item->Type() == PCB_VIA_T )
        {
            const PCB_VIA* via = static_cast<const PCB_VIA*>( item );

            line << "via " << utf8( via->GetNetname() ) << ' ' << via->GetPosition().x << ' '
                 << via->GetPosition().y << ' ' << via->GetWidth( PADSTACK::ALL_LAYERS ) << ' '
                 << via->GetDrillValue() << ' ' << layerName( via->TopLayer() ) << '-'
                 << layerName( via->BottomLayer() );
        }
        else if( item->Type() == PCB_ARC_T )
        {
            const PCB_ARC* arc = static_cast<const PCB_ARC*>( item );
            VECTOR2I       a = arc->GetStart();
            VECTOR2I       b = arc->GetEnd();

            if( std::tie( b.x, b.y ) < std::tie( a.x, a.y ) )
                std::swap( a, b );

            line << "arc " << utf8( arc->GetNetname() ) << ' ' << layerName( arc->GetLayer() )
                 << ' ' << a.x << ' ' << a.y << ' ' << arc->GetMid().x << ' ' << arc->GetMid().y
                 << ' ' << b.x << ' ' << b.y << ' ' << arc->GetWidth();
        }
        else if( item->Type() == PCB_TRACE_T )
        {
            const PCB_TRACK* track = static_cast<const PCB_TRACK*>( item );
            VECTOR2I         a = track->GetStart();
            VECTOR2I         b = track->GetEnd();

            if( std::tie( b.x, b.y ) < std::tie( a.x, a.y ) )
                std::swap( a, b );

            line << "track " << utf8( track->GetNetname() ) << ' '
                 << layerName( track->GetLayer() ) << ' ' << a.x << ' ' << a.y << ' ' << b.x << ' '
                 << b.y << ' ' << track->GetWidth();
        }
        else
        {
            continue;
        }

        lines.push_back( line.str() );
    }

    std::sort( lines.begin(), lines.end() );

    std::string digest;

    for( const std::string& line : lines )
        digest += line + '\n';

    return digest;
}


PNS::BRAID_PLACER* PCB_BRAID::StartEditing( PNS::ROUTER* aRouter, PNS_KICAD_IFACE_BASE& aIface,
                                           BOARD* aBoard, wxString& aWhy, int* aMissing )
{
    if( !aRouter || !aBoard || m_edits.m_spine.size() < 2 )
    {
        aWhy = _( "it has no spine" );
        return nullptr;
    }

    if( aRouter->RoutingInProgress() )
        aRouter->StopRouting();

    PNS::NODE* world = aRouter->GetWorld();

    TakeOutOfWorld( world );

    std::vector<PNS::ITEM*> items;

    for( PAD* pad : FindStartPads( aBoard, aMissing ) )
    {
        if( PNS::ITEM* item = world->FindItemByParent( pad ) )
            items.push_back( item );
    }

    if( items.size() < 2 )
    {
        aWhy = _( "fewer than two of its start pads are on the board" );
        return nullptr;
    }

    const VECTOR2I start = m_edits.m_spine.front();
    const int      front = aIface.GetPNSLayerFromBoardLayer( m_front );

    // As the braid mode sizes a new bundle: the first start pad's net class, the layer pair
    PNS::SIZES_SETTINGS sizes( aRouter->Sizes() );

    aIface.SetStartLayerFromPCBNew( m_front );
    aIface.ImportSizes( sizes, items[0], nullptr, start );
    sizes.ClearLayerPairs();
    sizes.AddLayerPair( front, aIface.GetPNSLayerFromBoardLayer( m_other ) );
    aRouter->UpdateSizes( sizes );
    aRouter->SetMode( PNS::PNS_MODE_ROUTE_BRAID );

    if( !aRouter->StartRouting( start, nullptr, front ) )
    {
        aWhy = wxString::Format( _( "the router did not start: %s" ), aRouter->FailureReason() );
        return nullptr;
    }

    auto stop =
            [&]( const wxString& aReason ) -> PNS::BRAID_PLACER*
            {
                aWhy = aReason;

                if( PNS::PLACEMENT_ALGO* placer = aRouter->Placer() )
                    placer->AbortPlacement();

                aRouter->StopRouting();
                return nullptr;
            };

    PNS::BRAID_PLACER* placer = dynamic_cast<PNS::BRAID_PLACER*>( aRouter->Placer() );

    if( !placer )
        return stop( _( "the router is not in braid mode" ) );

    ApplySettingsTo( *placer );
    placer->SetBundlePads( items );

    if( !placer->IsBundle() )
        return stop( _( "fewer than two of its start pads have a net of their own" ) );

    if( !placer->BeginEditingWith( Edits( aBoard, aIface, items ) ) )
        return stop( _( "its spine gives no bundle with the pads as they are" ) );

    return placer;
}


bool PCB_BRAID::Rebuild( PNS::ROUTER* aRouter, PNS_KICAD_IFACE_BASE& aIface, BOARD* aBoard,
                         wxString& aWhy )
{
    int                missing = 0;
    PNS::BRAID_PLACER* placer = StartEditing( aRouter, aIface, aBoard, aWhy, &missing );

    if( !placer )
        return false;

    auto stop =
            [&]( const wxString& aReason )
            {
                aWhy = aReason;
                placer->AbortPlacement();
                aRouter->StopRouting();
                return false;
            };

    const wxString refusal = placer->CommitRefusal();

    if( !refusal.IsEmpty() )
        return stop( refusal );

    // No worse: every net connected before still connected
    const std::vector<wxString> connected = connectedNames( *placer );
    std::vector<wxString>       lost;

    for( const wxString& name : m_connectedNets )
    {
        if( !std::binary_search( connected.begin(), connected.end(), name ) )
            lost.push_back( name );
    }

    if( !lost.empty() )
    {
        wxString names;

        for( const wxString& name : lost )
            names += ( names.IsEmpty() ? wxString() : wxString( wxS( ", " ) ) ) + name;

        if( missing > 0 )
        {
            return stop( wxString::Format( _( "start pads gone (%d); it would leave out %s" ),
                                           missing, names ) );
        }

        return stop( wxString::Format( _( "it would leave out %s, connected before" ), names ) );
    }

    if( !aRouter->FixRoute( m_edits.m_spine.back(), nullptr, true, false ) )
        return stop( _( "the router did not commit the bundle" ) );

    TakeFrom( *placer, aIface, aBoard );
    aRouter->StopRouting();
    return true;
}


// ---- Changes on the board ----


std::vector<PCB_BRAID::PAD_REF> PCB_BRAID::builtPads() const
{
    std::vector<PAD_REF> pads = m_startPads;
    pads.insert( pads.end(), m_dests.begin(), m_dests.end() );
    return pads;
}


std::string PCB_BRAID::PadSignature( BOARD* aBoard ) const
{
    std::ostringstream signature;

    for( const PAD_REF& ref : builtPads() )
    {
        if( PAD* pad = FindPad( aBoard, ref ) )
        {
            signature << utf8( pad->GetNetname() ) << '@' << pad->GetPosition().x << ','
                      << pad->GetPosition().y << ';';
        }
        else
        {
            signature << "-;";
        }
    }

    return signature.str();
}


bool PCB_BRAID::PadsChanged( BOARD* aBoard ) const
{
    if( m_startPads.empty() )
        return false;

    const std::string now = PadSignature( aBoard );

    return now != m_builtSignature && now != m_triedSignature;
}


// ---- The generator tool's calls ----


void PCB_BRAID::EditStart( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( aCommit )
    {
        if( IsNew() )
            aCommit->Add( this );
        else
            aCommit->Modify( this );
    }

    SetFlags( IN_EDIT );
    m_pending.clear();
    m_pendingValid = false;

    if( aTool )
    {
        aTool->ClearRouterChanges();
        aTool->Router()->SyncWorld();
    }
}


bool PCB_BRAID::Update( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( !( GetFlags() & IN_EDIT ) || !aTool || !aBoard )
        return false;

    const std::string signature = PadSignature( aBoard );
    wxString          why;

    aTool->ClearRouterChanges();

    if( !Rebuild( aTool->Router(), *aTool->GetInterface(), aBoard, why ) )
    {
        // The copper stays as it was: the braid says why it was not built again
        m_attention = why;
        m_triedSignature = signature;
        aTool->ClearRouterChanges();
        return false;
    }

    std::vector<BOARD_ITEM*> made;

    for( const GENERATOR_PNS_CHANGES& changes : aTool->GetRouterChanges() )
    {
        for( BOARD_ITEM* item : changes.addedItems )
            made.push_back( item );
    }

    aTool->ClearRouterChanges();

    // The same copper: nothing to change on the board
    if( CopperDigest( made ) == CopperDigest( Copper() ) )
    {
        for( BOARD_ITEM* item : made )
            delete item;

        return true;
    }

    for( BOARD_ITEM* item : made )
        item->SetParent( aBoard );

    m_pending = std::move( made );
    m_pendingValid = true;
    return true;
}


void PCB_BRAID::EditFinish( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( !( GetFlags() & IN_EDIT ) )
        return;

    ClearFlags( IN_EDIT );

    if( m_pendingValid && aCommit )
    {
        for( BOARD_ITEM* old : Copper() )
        {
            RemoveItem( old );
            aCommit->Remove( old );
        }

        for( BOARD_ITEM* item : m_pending )
        {
            aCommit->Add( item );
            AddItem( item );
        }
    }
    else
    {
        for( BOARD_ITEM* item : m_pending )
            delete item;
    }

    m_pending.clear();
    m_pendingValid = false;
}


void PCB_BRAID::EditCancel( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    ClearFlags( IN_EDIT );

    for( BOARD_ITEM* item : m_pending )
        delete item;

    m_pending.clear();
    m_pendingValid = false;
}


void PCB_BRAID::Remove( GENERATOR_TOOL* aTool, BOARD* aBoard, BOARD_COMMIT* aCommit )
{
    if( !aCommit )
        return;

    for( EDA_ITEM* member : GetItems() )
        aCommit->Remove( member );

    aCommit->Remove( this );
}


void PCB_BRAID::ShowPropertiesDialog( PCB_BASE_EDIT_FRAME* aEditFrame )
{
    // The braid edit mode, its handles and panel as they were at the accept
    if( aEditFrame && aEditFrame->GetToolManager() )
    {
        aEditFrame->GetToolManager()->PostAction( "pcbnew.InteractiveRouter.EditBraid",
                                                  static_cast<PCB_GENERATOR*>( this ) );
    }
}


// ---- Saving ----


std::string PCB_BRAID::ToJson() const
{
    json j;
    j["version"] = 1;

    json pads = json::array();

    for( const PAD_REF& ref : m_startPads )
        pads.push_back( padJson( ref ) );

    j["pads"] = pads;
    j["front"] = layerName( m_front );
    j["other"] = layerName( m_other );
    j["other_chosen"] = m_otherChosen ? json( layerName( *m_otherChosen ) ) : json();
    j["via_type"] = viaTypeName( m_viaType );
    j["settings"] = Settings();

    json spine = json::array();

    for( const VECTOR2I& p : m_edits.m_spine )
        spine.push_back( pointJson( p ) );

    j["spine"] = spine;
    j["nudges"] = m_edits.m_nudges;

    if( m_edits.m_groups )
    {
        json groups = json::array();

        for( const std::vector<wxString>& group : *m_edits.m_groups )
            groups.push_back( namesJson( group ) );

        j["groups"] = groups;
    }
    else
    {
        j["groups"] = json();
    }

    json peelNudges = json::object();

    for( const auto& [name, s] : m_edits.m_peelNudges )
        peelNudges[utf8( name )] = s;

    j["peel_nudges"] = peelNudges;
    j["peel_to_end"] = namesJson( std::vector<wxString>( m_edits.m_peelToEnd.begin(),
                                                         m_edits.m_peelToEnd.end() ) );
    j["layer_change"] = m_edits.m_layerChange ? json( *m_edits.m_layerChange ) : json();

    json detours = json::array();

    for( const auto& [at, side] : m_edits.m_detours )
        detours.push_back( json::array( { at.x, at.y, side } ) );

    j["detours"] = detours;

    json dests = json::array();

    for( const PAD_REF& ref : m_dests )
        dests.push_back( padJson( ref ) );

    j["built"] = { { "nets", namesJson( m_builtNets ) },
                   { "connected", namesJson( m_connectedNets ) },
                   { "dests", dests },
                   { "signature", m_builtSignature } };

    j["tried"] = m_triedSignature;
    j["attention"] = utf8( m_attention );

    return j.dump();
}


bool PCB_BRAID::FromJson( const std::string& aJson )
{
    json j = json::parse( aJson, nullptr, false );

    if( j.is_discarded() || !j.is_object() )
        return false;

    try
    {
        m_startPads.clear();

        for( const json& pad : j.value( "pads", json::array() ) )
            m_startPads.push_back( jsonPad( pad ) );

        m_front = layerFromName( j.value( "front", json() ), F_Cu );
        m_other = layerFromName( j.value( "other", json() ), B_Cu );
        m_otherChosen.reset();

        if( j.contains( "other_chosen" ) && j["other_chosen"].is_string() )
            m_otherChosen = layerFromName( j["other_chosen"], m_other );

        m_viaType = viaTypeFromName( j.value( "via_type", std::string( "through" ) ) );
        m_settings = j.value( "settings", json::object() ).dump();

        m_edits = EDITS();

        for( const json& p : j.value( "spine", json::array() ) )
            m_edits.m_spine.push_back( jsonPoint( p ) );

        for( const json& n : j.value( "nudges", json::array() ) )
            m_edits.m_nudges.push_back( n.get<double>() );

        if( j.contains( "groups" ) && j["groups"].is_array() )
        {
            std::vector<std::vector<wxString>> groups;

            for( const json& group : j["groups"] )
                groups.push_back( jsonNames( group ) );

            m_edits.m_groups = groups;
        }

        for( const auto& [name, s] : j.value( "peel_nudges", json::object() ).items() )
            m_edits.m_peelNudges[wxString::FromUTF8( name )] = s.get<double>();

        for( const wxString& name : jsonNames( j.value( "peel_to_end", json::array() ) ) )
            m_edits.m_peelToEnd.insert( name );

        if( j.contains( "layer_change" ) && j["layer_change"].is_number() )
            m_edits.m_layerChange = j["layer_change"].get<double>();

        for( const json& d : j.value( "detours", json::array() ) )
            m_edits.m_detours.emplace_back( VECTOR2I( d.at( 0 ).get<int>(), d.at( 1 ).get<int>() ),
                                            d.at( 2 ).get<int>() );

        const json built = j.value( "built", json::object() );

        m_builtNets = jsonNames( built.value( "nets", json::array() ) );
        m_connectedNets = jsonNames( built.value( "connected", json::array() ) );
        std::sort( m_connectedNets.begin(), m_connectedNets.end() );
        m_dests.clear();

        for( const json& pad : built.value( "dests", json::array() ) )
            m_dests.push_back( jsonPad( pad ) );

        m_builtSignature = built.value( "signature", std::string() );
        m_triedSignature = j.value( "tried", std::string() );
        m_attention = wxString::FromUTF8( j.value( "attention", std::string() ) );
    }
    catch( const std::exception& )
    {
        return false;
    }

    SetLayer( m_front );

    if( !m_edits.m_spine.empty() )
        m_origin = m_edits.m_spine.front();

    return true;
}


const STRING_ANY_MAP PCB_BRAID::GetProperties() const
{
    STRING_ANY_MAP props = PCB_GENERATOR::GetProperties();

    props.set( DEFINITION_KEY, wxString::FromUTF8( ToJson() ) );
    return props;
}


void PCB_BRAID::SetProperties( const STRING_ANY_MAP& aProps )
{
    PCB_GENERATOR::SetProperties( aProps );

    wxString definition;

    if( aProps.get_to( DEFINITION_KEY, definition ) )
        FromJson( utf8( definition ) );
}


std::vector<std::pair<wxString, wxVariant>> PCB_BRAID::GetRowData()
{
    return { { _HKI( "Nets" ), wxString::Format( wxS( "%d" ), (int) m_builtNets.size() ) },
             { _HKI( "Status" ), GetStatusText() } };
}


void PCB_BRAID::GetMsgPanelInfo( EDA_DRAW_FRAME* aFrame, std::vector<MSG_PANEL_ITEM>& aList )
{
    aList.emplace_back( _( "Braid" ), GetName() );
    aList.emplace_back( _( "Nets" ), wxString::Format( wxS( "%d of %d connected" ),
                                                       (int) m_connectedNets.size(),
                                                       (int) m_builtNets.size() ) );
    aList.emplace_back( _( "Layers" ), LSET::Name( m_front ) + wxS( " + " )
                                               + LSET::Name( m_other ) );
    aList.emplace_back( _( "Status" ), GetStatusText() );
}


void PCB_BRAID::swapData( BOARD_ITEM* aImage )
{
    PCB_BRAID* image = dynamic_cast<PCB_BRAID*>( aImage );

    wxCHECK( image, /* void */ );

    // An edit in progress keeps its own pending copper
    std::vector<BOARD_ITEM*> pending = std::move( m_pending );
    bool                     pendingValid = m_pendingValid;

    std::swap( *this, *image );

    m_pending = std::move( pending );
    m_pendingValid = pendingValid;
    image->m_pending.clear();
    image->m_pendingValid = false;

    // Regenerating replaces every member: the swapped-in members name this braid again
    swapChildOwnership( image );
}


static struct PCB_BRAID_DESC
{
    PCB_BRAID_DESC()
    {
        PROPERTY_MANAGER& propMgr = PROPERTY_MANAGER::Instance();
        REGISTER_TYPE( PCB_BRAID );
        propMgr.AddTypeCast( new TYPE_CAST<PCB_BRAID, PCB_GENERATOR> );
        propMgr.AddTypeCast( new TYPE_CAST<PCB_BRAID, BOARD_ITEM> );
        propMgr.InheritsAfter( TYPE_HASH( PCB_BRAID ), TYPE_HASH( PCB_GENERATOR ) );
        propMgr.InheritsAfter( TYPE_HASH( PCB_BRAID ), TYPE_HASH( BOARD_ITEM ) );

        const wxString groupTab = _HKI( "Braid" );

        propMgr.AddProperty( new PROPERTY<PCB_BRAID, wxString>( _HKI( "Braid Status" ),
                    NO_SETTER( PCB_BRAID, wxString ), &PCB_BRAID::GetStatusText ),
                    groupTab )
                .SetIsHiddenFromLibraryEditors();

        // A braid spans its two layers; its layer is its front layer, set by the braid mode
        propMgr.Mask( TYPE_HASH( PCB_BRAID ), TYPE_HASH( BOARD_ITEM ), _HKI( "Layer" ) );
    }
} _PCB_BRAID_DESC;


static GENERATORS_MGR::REGISTER<PCB_BRAID> registerMe;
