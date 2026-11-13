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

#include "braid_panel.h"

#include <algorithm>
#include <cmath>
#include <set>
#include <string>

#include <wx/button.h>
#include <wx/checkbox.h>
#include <wx/choice.h>
#include <wx/collpane.h>
#include <wx/panel.h>
#include <wx/scrolwin.h>
#include <wx/settings.h>
#include <wx/sizer.h>
#include <wx/slider.h>
#include <wx/spinctrl.h>
#include <wx/stattext.h>
#include <wx/textctrl.h>
#include <wx/textentry.h>
#include <wx/utils.h>

#include <advanced_config.h>
#include <base_units.h>
#include <class_draw_panel_gal.h>
#include <eda_draw_frame.h>
#include <ui_events.h>
#include <widgets/unit_binder.h>

#include "braid_trace.h"
#include "pns_braid_placer.h"


/// Milliseconds of quiet that end a run of changes (a slider drag, typing, stepping a number).
static constexpr int RUN_QUIET_MS = 600;


/// The panel's groups: each starts at its first parameter (BraidParams() order) and runs to
/// the next.  Shown as collapsible headings.
struct BRAID_GROUP
{
    const char* m_firstKey;
    wxString    m_title;
};


static const std::vector<BRAID_GROUP>& braidGroups()
{
    static const std::vector<BRAID_GROUP> groups = {
        { "lane_gap",        _( "Tracks and vias" ) },
        { "crossing_length", _( "Crossings and layers" ) },
        { "fan_style",       _( "Fans" ) },
        { "via_fan",         _( "Via fan and escapes" ) },
        { "peel_offs",       _( "Nets leaving along the way" ) },
    };

    return groups;
}


static double toMm( int aIU )
{
    return pcbIUScale.IUTomm( aIU );
}


static int fromMm( double aMm )
{
    return pcbIUScale.mmToIU( aMm );
}


static double slopeToDegrees( double aSlope )
{
    return std::atan( aSlope ) * 180.0 / M_PI;
}


static double degreesToSlope( double aDegrees )
{
    return std::tan( aDegrees * M_PI / 180.0 );
}


const std::vector<BRAID_PARAM>& BraidParams()
{
    using KIND = BRAID_PARAM::KIND;
    using PLACER = PNS::BRAID_PLACER;

    static const std::vector<BRAID_PARAM> params =
    {
        { "lane_gap", _( "Gap between tracks" ), _( "mm" ), KIND::LENGTH, 0.0, 5.0, 0.005, 0.0,
          _( "the clearance" ), wxEmptyString, wxEmptyString,
          _( "The copper gap between neighbouring tracks where no via is near; never below the "
             "clearance." ),
          []( const PLACER& p )
          {
              const int asked = p.LaneGap();
              return toMm( asked > 0 ? std::max( asked, p.Clearance() ) : p.Clearance() );
          },
          []( const PLACER& p ) { return toMm( p.Clearance() ); },
          []( PLACER& p, double v ) { return p.SetLaneGap( fromMm( v ) ); } },

        { "track_width", _( "Track width" ), _( "mm" ), KIND::LENGTH, 0.0, 5.0, 0.005, 0.0,
          _( "the net class's" ), wxEmptyString, wxEmptyString,
          _( "Every track of the bundle; never below the rules' minimum." ),
          []( const PLACER& p ) { return toMm( p.TrackWidth() ); },
          []( const PLACER& p ) { return toMm( p.MinTrackWidth() ); },
          []( PLACER& p, double v ) { return p.SetTrackWidth( fromMm( v ) ); } },

        { "via_diameter", _( "Via size" ), _( "mm" ), KIND::LENGTH, 0.0, 5.0, 0.005, 0.0,
          _( "the rules'" ), wxEmptyString, wxEmptyString,
          _( "Every via of the bundle; the lanes spread to this at the vias.  Never below the "
             "rules' minimum, nor less than the drill and the least annular ring." ),
          []( const PLACER& p ) { return toMm( p.ViaDiameter() ); },
          []( const PLACER& p ) { return toMm( p.MinViaDiameter() ); },
          []( PLACER& p, double v ) { return p.SetViaDiameter( fromMm( v ) ); } },

        { "via_drill", _( "Via drill" ), _( "mm" ), KIND::LENGTH, 0.0, 5.0, 0.005, 0.0,
          _( "the rules'" ), wxEmptyString, wxEmptyString,
          _( "The drill of every via of the bundle; never below the rules' minimum." ),
          []( const PLACER& p ) { return toMm( p.ViaDrill() ); },
          []( const PLACER& p ) { return toMm( p.MinViaDrill() ); },
          []( PLACER& p, double v ) { return p.SetViaDrill( fromMm( v ) ); } },

        { "ramp_slope", _( "Spread at vias" ), _( "deg" ), KIND::SLIDER,
          std::ceil( slopeToDegrees( PLACER::MIN_RAMP_SLOPE ) ),
          slopeToDegrees( PLACER::MAX_RAMP_SLOPE ), 1.0, 45.0, _( "45 degrees" ),
          _( "gentle" ), _( "sharp" ),
          _( "How steeply the lanes spread apart for the vias and close again: gentle is a long "
             "ramp, sharp is 45 degrees.  The spacing may ask for gentler still." ),
          []( const PLACER& p ) { return slopeToDegrees( p.RampSlope() ); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetRampSlope( degreesToSlope( v ) ); } },

        { "bend_radius", _( "Least bend radius" ), _( "mm" ), KIND::LENGTH, 0.0, 100.0, 0.05, 0.0,
          _( "the bundle's own" ), wxEmptyString, wxEmptyString,
          _( "The least radius the bundle's corners turn on; never below its own, half its width "
             "plus a pitch, the least that keeps the inner lane clear." ),
          []( const PLACER& p )
          {
              return toMm( std::max( p.MinBendRadiusAsked(), p.OwnBendRadius() ) );
          },
          []( const PLACER& p ) { return toMm( p.OwnBendRadius() ); },
          []( PLACER& p, double v ) { return p.SetMinBendRadius( fromMm( v ) ); } },

        { "arcs", _( "Arcs" ), wxEmptyString, KIND::CHECK, 0.0, 1.0, 1.0, 1.0, _( "on" ),
          wxEmptyString, wxEmptyString,
          _( "The curves as arc tracks: the corners as arcs concentric with the spine's, the ramps, "
             "crossings and fans as arcs within 3 micrometres of their curves.  Off, they are "
             "short straight segments." ),
          []( const PLACER& p ) { return p.FanParams().m_arcs ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetArcs( v != 0.0 ); } },

        { "crossing_length", _( "Crossing length" ), _( "%" ), KIND::SLIDER, 100.0,
          std::floor( 100.0 * PLACER::MAX_CROSSING_SLOPE / PLACER::MIN_CROSSING_SLOPE ), 1.0,
          100.0, _( "the shortest" ), _( "short" ), _( "long" ),
          _( "How quickly nets swap lanes in a stage: short is as steep as the spacing allows, "
             "long crosses more gently over more length." ),
          []( const PLACER& p ) { return 100.0 * PLACER::MAX_CROSSING_SLOPE / p.CrossingSlope(); },
          nullptr,
          []( PLACER& p, double v )
          {
              return p.SetCrossingSlope( PLACER::MAX_CROSSING_SLOPE * 100.0 / std::max( v, 1.0 ) );
          } },

        { "crossing_lead", _( "Lead at stage vias" ), _( "mm" ), KIND::LENGTH, 0.0, 10.0, 0.05,
          0.0, _( "none" ), wxEmptyString, wxEmptyString,
          _( "A straight run before and after a stage's vias, beyond what keeps the crossing clear "
             "of them." ),
          []( const PLACER& p ) { return toMm( p.CrossingLead() ); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetCrossingLead( fromMm( v ) ); } },

        { "other_layer", _( "Other layer" ), wxEmptyString, KIND::LAYER, 0.0, 0.0, 0.0, -1.0,
          _( "the layer pair's" ), wxEmptyString, wxEmptyString,
          _( "The layer the bundle's crossing nets dive to; the vias span the pair." ),
          []( const PLACER& p ) { return (double) p.BundleLayers().m_other; },
          nullptr,
          []( PLACER& p, double v )
          {
              return v < 0.0 ? p.ResetOtherLayer() : p.SetOtherLayer( KiROUND( v ) );
          } },

        { "layer_change", _( "Change layer" ), wxEmptyString, KIND::CHECK, 0.0, 1.0, 1.0, 0.0,
          _( "off" ), wxEmptyString, wxEmptyString,
          _( "The whole bundle changes to the other layer along the way, every net by a via in "
             "one row.  On puts the change half way; drag its pill along the spine, or press V "
             "over the bundle to put it there; double-click the pill to take it away." ),
          []( const PLACER& p ) { return p.LayerChangeAsked() ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v )
          {
              if( v == 0.0 )
                  return p.SetLayerChange( std::nullopt );

              if( p.LayerChangeAsked() || !p.Bundle() )
                  return false;

              return p.SetLayerChange( p.Bundle()->Length() / 2.0 );
          } },

        { "uniform_pitch", _( "One pitch throughout" ), wxEmptyString, KIND::CHECK, 0.0, 1.0,
          1.0, 0.0, _( "off" ), wxEmptyString, wxEmptyString,
          _( "Keep the lanes at the via pitch the whole way instead of spreading only at the "
             "vias." ),
          []( const PLACER& p ) { return p.UniformPitch() ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetUniformPitch( v != 0.0 ); } },

        { "commit_left_out", _( "Commit nets left out" ), wxEmptyString, KIND::CHECK, 0.0, 1.0,
          1.0, 0.0, _( "off" ), wxEmptyString, wxEmptyString,
          _( "Accept commits the nets a fan or a peel left out too, their copper stopping where "
             "it stops; off, only the nets that connect are committed and the rest stay "
             "ratsnest." ),
          []( const PLACER& p ) { return p.CommitLeftOut() ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v )
          {
              const bool was = p.CommitLeftOut();
              p.SetCommitLeftOut( v != 0.0 );
              return was != ( v != 0.0 );
          } },

        { "through_vias_only", _( "Through vias only" ), wxEmptyString, KIND::CHECK, 0.0, 1.0,
          1.0, -1.0, _( "as the board (on when it has no blind or buried via)" ), wxEmptyString,
          wxEmptyString,
          _( "Vias through the whole board, never blind or buried, whatever the layer pair." ),
          []( const PLACER& p ) { return p.ThroughViasOnly() ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v )
          {
              return p.SetThroughViasOnly( v < 0.0 ? std::nullopt
                                                   : std::optional<bool>( v != 0.0 ) );
          } },

        { "fan_style", _( "Fan style" ), wxEmptyString, KIND::CHOICE, 0.0, 1.0, 1.0, 0.0,
          _( "curved" ), wxEmptyString, wxEmptyString,
          _( "How each net turns from its lane into its pad: on a smooth curve, or once at 45 "
             "degrees." ),
          []( const PLACER& p )
          {
              return p.FanParams().m_style == PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE ? 1.0 : 0.0;
          },
          nullptr,
          []( PLACER& p, double v )
          {
              return p.SetFanStyle( KiROUND( v ) == 1 ? PNS::BRAID_FAN_PARAMS::STYLE::STAIRCASE
                                                      : PNS::BRAID_FAN_PARAMS::STYLE::CURVED );
          },
          { _( "Curved" ), _( "45 degrees" ) } },

        { "fan_min_radius", _( "Fan least radius" ), _( "mm" ), KIND::LENGTH, 0.0, 20.0, 0.05, 0.0,
          _( "one track pitch" ), wxEmptyString, wxEmptyString,
          _( "The tightest a curved fan track bends; by default one track pitch, as the body's "
             "innermost lane." ),
          []( const PLACER& p ) { return toMm( p.FanMinRadius() ); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetFanMinRadius( fromMm( v ) ); } },

        { "fan_stagger", _( "Fan spread" ), _( "%" ), KIND::SLIDER, 0.0,
          100.0 * PLACER::MAX_FAN_STAGGER, 1.0, 20.0, _( "20%" ), _( "together" ),
          _( "staggered" ),
          _( "How early the nets start to spread toward their pads: together, all at once; "
             "staggered, a net shifting less starts later, leaving its neighbour room first." ),
          []( const PLACER& p ) { return 100.0 * p.FanParams().m_deltaStagger; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetFanStagger( v / 100.0 ); } },

        { "fan_handle", _( "Fan tightness" ), _( "%" ), KIND::SLIDER,
          100.0 * PLACER::MIN_FAN_HANDLE, 100.0 * PLACER::MAX_FAN_HANDLE, 1.0, 33.0,
          _( "a third" ), _( "tight" ), _( "loose" ),
          _( "The fan curves' handles, as a share of the distance they span: tight turns close to "
             "the lane and the pad, loose spreads each turn along the curve." ),
          []( const PLACER& p ) { return 100.0 * p.FanParams().m_handle; },
          nullptr,
          []( PLACER& p, double v )
          {
              // The slider's 33 is the default third exactly
              return p.SetFanHandle( KiROUND( v ) == 33 ? 1.0 / 3.0 : v / 100.0 );
          } },

        { "fan_pad_run", _( "Fan run out of pad" ), _( "mm" ), KIND::LENGTH, 0.0, 10.0, 0.05, 0.0,
          _( "none" ), wxEmptyString, wxEmptyString,
          _( "The straight run out of a pad, beyond its clearance, before a curved fan turns." ),
          []( const PLACER& p ) { return toMm( p.FanParams().m_padRun ); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetFanPadRun( fromMm( v ) ); } },

        { "via_fan", _( "Via fan" ), wxEmptyString, KIND::CHECK, 0.0, 1.0, 1.0, 1.0, _( "on" ),
          wxEmptyString, wxEmptyString,
          _( "The nets that change layer at an end have their vias planned together, in "
             "staggered rows between the body and the pads.  Off, each net finds its own via." ),
          []( const PLACER& p ) { return p.FanParams().m_viaFan ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetViaFan( v != 0.0 ); } },

        { "via_fan_rows", _( "Via fan rows" ), wxEmptyString, KIND::COUNT, 1.0,
          PLACER::MAX_VIA_FAN_ROWS, 1.0, 2.0, _( "two (a zig-zag)" ), wxEmptyString,
          wxEmptyString,
          _( "The most rows the via fan staggers its vias in: one row, a zig-zag of two, or "
             "more." ),
          []( const PLACER& p ) { return (double) p.FanParams().m_viaFanRows; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetViaFanRows( KiROUND( v ) ); } },

        { "via_fan_margin", _( "Via fan margin" ), _( "mm" ), KIND::LENGTH, 0.0, 2.0, 0.01, 0.0,
          _( "none" ), wxEmptyString, wxEmptyString,
          _( "Room kept beyond the spacing between the via fan's vias, and around a track "
             "passing between two of them." ),
          []( const PLACER& p ) { return toMm( p.FanParams().m_viaFanMargin ); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetViaFanMargin( fromMm( v ) ); } },

        { "via_fan_shifts", _( "Via fan tries back" ), wxEmptyString, KIND::COUNT, 0.0,
          PLACER::MAX_VIA_FAN_SHIFTS, 1.0, 12.0, _( "12" ), wxEmptyString, wxEmptyString,
          _( "When the via rows do not fit by the pads, how many more times they are tried "
             "further toward the body." ),
          []( const PLACER& p ) { return (double) p.FanParams().m_viaFanShifts; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetViaFanShifts( KiROUND( v ) ); } },

        { "via_fan_candidates", _( "Via fan patterns weighed" ), wxEmptyString, KIND::COUNT, 1.0,
          PLACER::MAX_VIA_FAN_CANDIDATES, 1.0, 6.0, _( "6" ), wxEmptyString, wxEmptyString,
          _( "Of the via patterns where the most vias fit, how many are weighed further by their "
             "tracks into the pads.  More may find a better one, and costs time." ),
          []( const PLACER& p ) { return (double) p.FanParams().m_viaFanCandidates; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetViaFanCandidates( KiROUND( v ) ); } },

        { "escape_spots", _( "Escape via spots" ), wxEmptyString, KIND::COUNT, 0.0,
          PLACER::MAX_ESCAPE_SPOTS, 1.0, 8.0, _( "8" ), wxEmptyString, wxEmptyString,
          _( "A pad with no clean way in (deep in a pin field) is reached by a via beside it, "
             "between its neighbours: how many spots around it are tried, toward the body first.  "
             "0: none." ),
          []( const PLACER& p ) { return (double) p.FanParams().m_escapeSpots; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetEscapeSpots( KiROUND( v ) ); } },

        { "via_in_pad", _( "Via in pad" ), wxEmptyString, KIND::CHECK, 0.0, 1.0, 1.0, 0.0,
          _( "off" ), wxEmptyString, wxEmptyString,
          _( "A via in the pad itself when nothing beside it is free.  Only where the board has "
             "filled, capped vias in pads." ),
          []( const PLACER& p ) { return p.FanParams().m_viaInPad ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetViaInPad( v != 0.0 ); } },

        { "facing_rows", _( "Facing rows pad to pad" ), wxEmptyString, KIND::CHECK, 0.0, 1.0, 1.0,
          1.0, _( "on" ), wxEmptyString, wxEmptyString,
          _( "Two rows of pads facing each other, too close for a body: no body, each net one "
             "curve from pad to pad, when that connects more." ),
          []( const PLACER& p ) { return p.FanParams().m_facingRows ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetFacingRows( v != 0.0 ); } },

        { "peel_offs", _( "Nets leave along the way" ), wxEmptyString, KIND::CHECK, 0.0, 1.0,
          1.0, 1.0, _( "on" ), wxEmptyString, wxEmptyString,
          _( "Each net goes to its first pad beside the spine and peels off there; the rest "
             "carry on.  Off, every net rides to its pad nearest the spine's end." ),
          []( const PLACER& p ) { return p.PeelOffs() ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetPeelOffs( v != 0.0 ); } },

        { "narrowing", _( "Where nets leave" ), wxEmptyString, KIND::CHOICE, 0.0, 1.0, 1.0, 0.0,
          _( "close ranks" ), wxEmptyString, wxEmptyString,
          _( "Close ranks: the nets still in the bundle carry on, the body narrows and is "
             "checked as narrower.  Fixed lanes: the body is checked at its full width all the "
             "way, as the prototype." ),
          []( const PLACER& p )
          {
              return p.Narrowing() == PNS::BRAID_PLACER::NARROWING::FIXED ? 1.0 : 0.0;
          },
          nullptr,
          []( PLACER& p, double v )
          {
              return p.SetNarrowing( KiROUND( v ) == 1 ? PNS::BRAID_PLACER::NARROWING::FIXED
                                                       : PNS::BRAID_PLACER::NARROWING::FAR_EDGE );
          },
          { _( "Close ranks" ), _( "Fixed lanes" ) } },

        { "peel_length", _( "Peel length" ), _( "mm" ), KIND::LENGTH, 0.0, 20.0, 0.05, 0.0,
          _( "three track pitches" ), wxEmptyString, wxEmptyString,
          _( "How far apart along the spine nets leave on the same side." ),
          []( const PLACER& p ) { return toMm( p.PeelLength() ); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetPeelLength( fromMm( v ) ); } },

        { "destination_reach", _( "Destination reach" ), _( "mm" ), KIND::LENGTH, 0.0, 100.0, 0.5,
          pcbIUScale.IUTomm( PLACER::DEFAULT_DESTINATION_REACH ), _( "12 mm" ), wxEmptyString,
          wxEmptyString,
          _( "How near the spine a net's pad must lie to be its destination along the way; a "
             "pad further off is not reached." ),
          []( const PLACER& p ) { return toMm( p.DestinationReach() ); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetDestinationReach( fromMm( v ) ); } },

        { "row_alongside", _( "Row alongside drops off" ), wxEmptyString, KIND::CHECK, 0.0, 1.0,
          1.0, 1.0, _( "on" ), wxEmptyString, wxEmptyString,
          _( "End pads in a row alongside the spine's last stretch drop off one by one by the "
             "side, as peel-offs, not into an end fan." ),
          []( const PLACER& p ) { return p.RowAlongside() ? 1.0 : 0.0; },
          nullptr,
          []( PLACER& p, double v ) { return p.SetRowAlongside( v != 0.0 ); } },

        { "row_pads", _( "Row alongside: pads" ), wxEmptyString, KIND::COUNT, 2.0, 64.0, 1.0, 3.0,
          _( "3" ), wxEmptyString, wxEmptyString,
          _( "The fewest end pads in a row that make it a row alongside." ),
          []( const PLACER& p ) { return (double) p.RowPads(); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetRowPads( KiROUND( v ) ); } },

        { "row_angle", _( "Row alongside: angle" ), _( "deg" ), KIND::SLIDER,
          PLACER::MIN_ROW_ANGLE, PLACER::MAX_ROW_ANGLE, 1.0, 30.0, _( "30 degrees" ),
          _( "strict" ), _( "loose" ),
          _( "How far from the spine's direction the row may turn and still count as alongside." ),
          []( const PLACER& p ) { return p.RowAngle(); },
          nullptr,
          []( PLACER& p, double v ) { return p.SetRowAngle( v ); } },
    };

    return params;
}


bool BraidParamShown( const BRAID_PARAM& aParam, bool aShowAll )
{
    // The engine's tuning: in the project file, not in front of the user
    static const std::set<std::string> hidden = {
        "via_diameter",      "via_drill",        "crossing_lead",   "commit_left_out",
        "through_vias_only", "fan_min_radius",   "fan_pad_run",     "via_fan_rows",
        "via_fan_margin",    "via_fan_shifts",   "via_fan_candidates", "escape_spots",
        "via_in_pad",        "facing_rows",      "narrowing",       "destination_reach",
        "row_alongside",     "row_pads",         "row_angle" };

    return aShowAll || !hidden.count( aParam.m_key );
}


long long BraidLengthStep( EDA_UNITS aUnits, double aStepMm )
{
    switch( aUnits )
    {
    case EDA_UNITS::MILS:
    {
        // Whole mils; half a mil for a step finer than a mil
        const double mils = aStepMm / 0.0254;
        const double step = mils < 1.0 ? 0.5 : std::round( mils );

        return KiROUND( step * 0.0254 * pcbIUScale.IU_PER_MM );
    }

    case EDA_UNITS::INCH:
    {
        // Thousandths; half of one for a step finer than a thousandth
        const double thou = aStepMm / 0.0254;
        const double step = thou < 1.0 ? 0.5 : std::round( thou );

        return KiROUND( step * 0.0254 * pcbIUScale.IU_PER_MM );
    }

    default:
        return KiROUND( aStepMm * pcbIUScale.IU_PER_MM );
    }
}


BRAID_PANEL::ROW::ROW() = default;
BRAID_PANEL::ROW::ROW( ROW&& ) = default;
BRAID_PANEL::ROW::~ROW() = default;


BRAID_PANEL_APPLY::OUTCOME BRAID_PANEL_APPLY::Apply( PNS::BRAID_PLACER&        aPlacer,
                                                     const BRAID_PANEL_CHANGE& aChange )
{
    using PHASE = BRAID_PANEL_CHANGE::PHASE;

    const BRAID_PARAM& param = BraidParams()[aChange.m_param];
    const wxString     key = wxString::FromUTF8( param.m_key );
    OUTCOME            outcome;

    switch( aChange.m_phase )
    {
    case PHASE::BEGIN:
        // A run of changes (a slider drag, typing) is one edit step while editing
        if( m_step )
            aPlacer.EndEditStep();

        m_step = aPlacer.IsEditing() && aPlacer.BeginEditStep();

        BRAID_TRACE( wxT( "panel: %s run begins%s" ), key,
                     m_step ? wxT( ", one edit step" ) : wxT( "" ) );
        return outcome;

    case PHASE::SET:
        outcome.m_changed = param.m_set( aPlacer, aChange.m_value );
        break;

    case PHASE::RESET:
        outcome.m_changed = param.m_set( aPlacer, param.m_default );
        break;

    case PHASE::END:
        if( m_step )
        {
            bool step = aPlacer.EndEditStep();

            BRAID_TRACE( wxT( "panel: %s run ends: edit step %s; %d to undo, %d to redo" ), key,
                         step ? wxT( "recorded" ) : wxT( "not recorded (nothing changed)" ),
                         aPlacer.UndoSteps(), aPlacer.RedoSteps() );
        }
        else
        {
            BRAID_TRACE( wxT( "panel: %s run ends" ), key );
        }

        m_step = false;
        outcome.m_count = true;
        outcome.m_redraw = true;
        return outcome;
    }

    BRAID_TRACE( wxT( "panel: %s %s %.4f: %s; now %.4f %s" ),
                 aChange.m_phase == PHASE::RESET ? wxT( "reset" ) : wxT( "set" ), key,
                 aChange.m_phase == PHASE::RESET ? param.m_default : aChange.m_value,
                 outcome.m_changed ? wxT( "changed" ) : wxT( "no change" ),
                 param.m_get ? param.m_get( aPlacer ) : 0.0, param.m_unit );

    // A change on its own is done: count its collisions.  In a run, at its end.
    outcome.m_count = !m_step;
    outcome.m_redraw = outcome.m_changed;
    return outcome;
}


bool BRAID_PANEL_APPLY::EndStep( PNS::BRAID_PLACER* aPlacer )
{
    if( !m_step )
        return false;

    m_step = false;
    return aPlacer && aPlacer->EndEditStep();
}


void BRAID_PANEL_LINK::Deliver( const BRAID_PANEL_CHANGE& aChange ) const
{
    if( m_toolWaiting && m_toolWaiting() )
    {
        if( m_runNow )
            m_runNow( aChange );
    }
    else if( m_post )
    {
        m_post( aChange );
    }

    // Repainted now, the canvas untouched
    if( m_refresh )
        m_refresh();
}


BRAID_PANEL::BRAID_PANEL( wxWindow* aParent, EDA_DRAW_FRAME* aFrame ) :
        wxPanel( aParent, wxID_ANY ),
        m_frame( aFrame ),
        m_scroll( nullptr ),
        m_viaType( nullptr ),
        m_runTimer( this ),
        m_runParam( -1 ),
        m_syncing( false )
{
    build();

    Bind( wxEVT_CHAR_HOOK, &BRAID_PANEL::onCharHook, this );
    Bind( wxEVT_TIMER, &BRAID_PANEL::onRunTimer, this, m_runTimer.GetId() );

    // The frame's units changed: the floors and tips follow (the lengths' binders follow
    // on their own)
    if( m_frame )
        m_frame->Bind( EDA_EVT_UNITS_CHANGED, &BRAID_PANEL::onUnitsChanged, this );
}


BRAID_PANEL::~BRAID_PANEL()
{
    if( m_frame )
        m_frame->Unbind( EDA_EVT_UNITS_CHANGED, &BRAID_PANEL::onUnitsChanged, this );

    m_runTimer.Stop();
}


void BRAID_PANEL::build()
{
    using KIND = BRAID_PARAM::KIND;

    const std::vector<BRAID_PARAM>& params = BraidParams();

    // Scrolled when taller than the pane; a collapsible heading per group
    m_scroll = new wxScrolledWindow( this, wxID_ANY, wxDefaultPosition, wxDefaultSize,
                                     wxVSCROLL );
    m_scroll->SetScrollRate( 0, FromDIP( 8 ) );

    wxBoxSizer*      top = new wxBoxSizer( wxVERTICAL );
    wxFlexGridSizer* grid = nullptr;
    wxWindow*        panel = nullptr;
    wxString         notes;

    m_rows.resize( params.size() );
    m_shown.assign( params.size(), std::nan( "" ) );

    const bool         showAll = ADVANCED_CFG::GetCfg().m_RouteShowAllOptions;
    const BRAID_GROUP* begins = nullptr;

    for( int i = 0; i < (int) params.size(); i++ )
    {
        const BRAID_PARAM& param = params[i];
        ROW&               row = m_rows[i];

        // A group begins: its heading, its own grid, at its first parameter shown (a group
        // with none shown has no heading)
        for( const BRAID_GROUP& group : braidGroups() )
        {
            if( std::string( group.m_firstKey ) == param.m_key )
                begins = &group;
        }

        // Hidden: no control (the row stays empty; the value is kept with the project)
        if( !BraidParamShown( param, showAll ) )
            continue;

        if( begins || !grid )
        {
            if( grid && panel )
            {
                wxBoxSizer* inner = new wxBoxSizer( wxVERTICAL );
                inner->Add( grid, 0, wxEXPAND | wxALL, FromDIP( 4 ) );
                panel->SetSizer( inner );
            }

            wxCollapsiblePane* pane = new wxCollapsiblePane( m_scroll, wxID_ANY,
                                                             begins ? begins->m_title
                                                                    : wxString( _( "Braid" ) ),
                                                             wxDefaultPosition, wxDefaultSize,
                                                             wxCP_DEFAULT_STYLE
                                                                     | wxCP_NO_TLW_RESIZE );
            pane->Expand();
            pane->Bind( wxEVT_COLLAPSIBLEPANE_CHANGED,
                        [this]( wxCollapsiblePaneEvent& )
                        {
                            relayout();
                        } );
            top->Add( pane, 0, wxEXPAND | wxLEFT | wxRIGHT | wxTOP, FromDIP( 4 ) );

            panel = pane->GetPane();
            grid = new wxFlexGridSizer( 5, FromDIP( 2 ), FromDIP( 6 ) );
            grid->AddGrowableCol( 1 );
            begins = nullptr;
        }

        wxStaticText* name = new wxStaticText( panel, wxID_ANY, param.m_name );
        wxWindow*          control = nullptr;

        grid->Add( name, 0, wxALIGN_CENTER_VERTICAL );

        switch( param.m_kind )
        {
        case KIND::LENGTH:
            // In the frame's units; typed with units too ("8mil", "0.2mm"); the arrow keys step
            row.m_text = new wxTextCtrl( panel, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                         wxSize( FromDIP( 90 ), -1 ), wxTE_PROCESS_ENTER );
            row.m_text->Bind( wxEVT_TEXT_ENTER,
                              [this, i]( wxCommandEvent& )
                              {
                                  if( m_syncing )
                                      return;

                                  // Typed and entered: the value now, the keys back
                                  sendLength( i, false );
                                  giveBackFocus( true );
                              } );
            row.m_text->Bind( wxEVT_KILL_FOCUS,
                              [this, i]( wxFocusEvent& aEvent )
                              {
                                  aEvent.Skip();

                                  if( !m_syncing )
                                      CallAfter( [this, i]() { sendLength( i, false ); } );
                              } );
            control = row.m_text;
            break;

        case KIND::COUNT:
            row.m_spin = new wxSpinCtrlDouble( panel, wxID_ANY, wxEmptyString, wxDefaultPosition,
                                               wxSize( FromDIP( 90 ), -1 ),
                                               wxSP_ARROW_KEYS | wxTE_PROCESS_ENTER,
                                               param.m_min, param.m_max, param.m_min,
                                               param.m_step );
            row.m_spin->SetDigits( 0 );
            row.m_spin->Bind( wxEVT_SPINCTRLDOUBLE,
                              [this, i]( wxSpinDoubleEvent& aEvent )
                              {
                                  if( !m_syncing )
                                      sendInRun( i, aEvent.GetValue() );
                              } );
            row.m_spin->Bind( wxEVT_TEXT_ENTER,
                              [this, i]( wxCommandEvent& )
                              {
                                  if( m_syncing )
                                      return;

                                  // Typed and entered: the value now, the run over, the keys back
                                  sendInRun( i, m_rows[i].m_spin->GetValue() );
                                  endRun();
                                  giveBackFocus( true );
                              } );
            control = row.m_spin;
            break;

        case KIND::SLIDER:
        {
            wxBoxSizer* box = new wxBoxSizer( wxHORIZONTAL );

            row.m_slider = new wxSlider( panel, wxID_ANY, KiROUND( param.m_default ),
                                         KiROUND( param.m_min ), KiROUND( param.m_max ),
                                         wxDefaultPosition, wxSize( FromDIP( 110 ), -1 ) );
            row.m_slider->Bind( wxEVT_SLIDER,
                                [this, i]( wxCommandEvent& aEvent )
                                {
                                    if( !m_syncing )
                                        sendInRun( i, aEvent.GetInt() );
                                } );

            // The drag let go: the run is over (the quiet timer ends it where this is not sent)
            row.m_slider->Bind( wxEVT_SCROLL_THUMBRELEASE,
                                [this]( wxScrollEvent& aEvent )
                                {
                                    aEvent.Skip();
                                    endRun();
                                    giveBackFocus();
                                } );

            box->Add( new wxStaticText( panel, wxID_ANY, param.m_lowWord ), 0,
                      wxALIGN_CENTER_VERTICAL | wxRIGHT, FromDIP( 2 ) );
            box->Add( row.m_slider, 1, wxALIGN_CENTER_VERTICAL );
            box->Add( new wxStaticText( panel, wxID_ANY, param.m_highWord ), 0,
                      wxALIGN_CENTER_VERTICAL | wxLEFT, FromDIP( 2 ) );
            grid->Add( box, 0, wxEXPAND | wxALIGN_CENTER_VERTICAL );
            row.m_slider->SetToolTip( param.m_note );
            break;
        }

        case KIND::CHECK:
            row.m_check = new wxCheckBox( panel, wxID_ANY, wxEmptyString );
            row.m_check->Bind( wxEVT_CHECKBOX,
                               [this, i]( wxCommandEvent& aEvent )
                               {
                                   if( m_syncing )
                                       return;

                                   endRun();
                                   send( i, BRAID_PANEL_CHANGE::PHASE::SET,
                                         aEvent.IsChecked() ? 1.0 : 0.0 );
                                   giveBackFocus();
                               } );
            control = row.m_check;
            break;

        case KIND::LAYER:
            row.m_choice = new wxChoice( panel, wxID_ANY );
            row.m_choice->Bind( wxEVT_CHOICE,
                                [this, i]( wxCommandEvent& aEvent )
                                {
                                    const int sel = aEvent.GetSelection();

                                    if( m_syncing || sel < 0
                                        || sel >= (int) m_rows[i].m_layers.size() )
                                    {
                                        return;
                                    }

                                    endRun();
                                    send( i, BRAID_PANEL_CHANGE::PHASE::SET,
                                          m_rows[i].m_layers[sel] );
                                    giveBackFocus();
                                } );
            control = row.m_choice;
            break;

        case KIND::CHOICE:
            row.m_choice = new wxChoice( panel, wxID_ANY );

            for( const wxString& choice : param.m_choices )
                row.m_choice->Append( choice );

            row.m_choice->Bind( wxEVT_CHOICE,
                                [this, i]( wxCommandEvent& aEvent )
                                {
                                    if( m_syncing || aEvent.GetSelection() < 0 )
                                        return;

                                    endRun();
                                    send( i, BRAID_PANEL_CHANGE::PHASE::SET,
                                          aEvent.GetSelection() );
                                    giveBackFocus();
                                } );
            control = row.m_choice;
            break;

        case KIND::DISABLED:
            // Shown greyed, with why in the notes below
            control = new wxStaticText( panel, wxID_ANY, _( "(not yet)" ) );
            control->Enable( false );
            notes += ( notes.IsEmpty() ? wxString() : wxString( wxT( "\n" ) ) ) + param.m_name
                     + wxT( ": " ) + param.m_note;
            break;
        }

        if( control )
        {
            grid->Add( control, 0, wxEXPAND | wxALIGN_CENTER_VERTICAL );

            if( param.m_kind != KIND::DISABLED )
                control->SetToolTip( param.m_note );
        }

        // The value with its unit where the control does not show it; the unit alone else
        row.m_value = new wxStaticText( panel, wxID_ANY, param.m_unit );
        grid->Add( row.m_value, 0, wxALIGN_CENTER_VERTICAL );

        // A length: the frame's units, following a change of them (the unit label too)
        if( param.m_kind == KIND::LENGTH )
        {
            row.m_binder = std::make_unique<UNIT_BINDER>( m_frame, nullptr, row.m_text,
                                                          row.m_value, true, false );
        }

        row.m_floor = new wxStaticText( panel, wxID_ANY, wxEmptyString );
        row.m_floor->SetForegroundColour( wxSystemSettings::GetColour( wxSYS_COLOUR_GRAYTEXT ) );
        grid->Add( row.m_floor, 0, wxALIGN_CENTER_VERTICAL );

        if( param.m_kind != KIND::DISABLED )
        {
            row.m_reset = new wxButton( panel, wxID_ANY, _( "Reset" ), wxDefaultPosition,
                                        wxDefaultSize, wxBU_EXACTFIT );
            row.m_reset->SetToolTip( wxString::Format( _( "Back to %s" ), param.m_defaultText ) );
            row.m_reset->Bind( wxEVT_BUTTON,
                               [this, i]( wxCommandEvent& )
                               {
                                   endRun();
                                   send( i, BRAID_PANEL_CHANGE::PHASE::RESET );
                                   giveBackFocus();
                               } );
            grid->Add( row.m_reset, 0, wxALIGN_CENTER_VERTICAL );
        }
        else
        {
            grid->AddSpacer( 0 );
        }

        // The via type the other layer gives, as words, under the layer choice
        if( param.m_kind == KIND::LAYER )
        {
            m_viaType = new wxStaticText( panel, wxID_ANY, wxEmptyString );
            m_viaType->SetForegroundColour(
                    wxSystemSettings::GetColour( wxSYS_COLOUR_GRAYTEXT ) );
            grid->AddSpacer( 0 );
            grid->Add( m_viaType, 0, wxALIGN_CENTER_VERTICAL );

            for( int k = 0; k < 3; k++ )
                grid->AddSpacer( 0 );
        }
    }

    if( grid && panel )
    {
        wxBoxSizer* inner = new wxBoxSizer( wxVERTICAL );
        inner->Add( grid, 0, wxEXPAND | wxALL, FromDIP( 4 ) );
        panel->SetSizer( inner );
    }

    if( !notes.IsEmpty() )
    {
        wxStaticText* text = new wxStaticText( m_scroll, wxID_ANY, notes );
        text->SetForegroundColour( wxSystemSettings::GetColour( wxSYS_COLOUR_GRAYTEXT ) );
        text->Wrap( FromDIP( 300 ) );
        top->Add( text, 0, wxEXPAND | wxALL, FromDIP( 8 ) );
    }

    m_scroll->SetSizer( top );

    wxBoxSizer* outer = new wxBoxSizer( wxVERTICAL );
    outer->Add( m_scroll, 1, wxEXPAND );
    SetSizer( outer );
    relayout();
}


void BRAID_PANEL::onUnitsChanged( wxCommandEvent& aEvent )
{
    aEvent.Skip();
    relabel();
    relayout();
}


void BRAID_PANEL::relabel()
{
    using KIND = BRAID_PARAM::KIND;

    const std::vector<BRAID_PARAM>& params = BraidParams();
    const EDA_UNITS                 units = m_frame ? m_frame->GetUserUnits() : EDA_UNITS::MM;

    for( int i = 0; i < (int) params.size() && i < (int) m_rows.size(); i++ )
    {
        const BRAID_PARAM& param = params[i];
        ROW&               row = m_rows[i];

        if( param.m_kind != KIND::LENGTH )
            continue;

        if( row.m_floor )
        {
            row.m_floor->SetLabel( row.m_floorMm >= 0.0 && param.m_floor
                                           ? wxString::Format( _( "min %s" ),
                                                               PNS::BRAID_PLACER::LengthIn(
                                                                       units,
                                                                       fromMm( row.m_floorMm ),
                                                                       3 ) )
                                           : wxString() );
        }

        // A length's default, when it is one, in the units shown
        if( row.m_reset && param.m_default > 0.0 )
        {
            row.m_reset->SetToolTip( wxString::Format(
                    _( "Back to %s" ),
                    PNS::BRAID_PLACER::LengthIn( units, fromMm( param.m_default ), 1 ) ) );
        }
    }
}


void BRAID_PANEL::sendLength( int aParam, bool aInRun )
{
    if( aParam < 0 || aParam >= (int) m_rows.size() || !m_rows[aParam].m_binder )
        return;

    const double value = toMm( (int) m_rows[aParam].m_binder->GetValue() );

    // Unchanged (the focus left a number not touched): nothing to send
    if( !aInRun && std::abs( value - m_shown[aParam] ) < 1e-7 )
        return;

    if( aInRun )
    {
        sendInRun( aParam, value );
    }
    else
    {
        endRun();
        send( aParam, BRAID_PANEL_CHANGE::PHASE::SET, value );
    }
}


int BRAID_PANEL::rowOf( wxWindow* aWindow ) const
{
    for( int i = 0; aWindow && i < (int) m_rows.size(); i++ )
    {
        const ROW& row = m_rows[i];

        for( wxWindow* w : std::initializer_list<wxWindow*>{ row.m_spin, row.m_text } )
        {
            if( w && ( aWindow == w || aWindow->GetParent() == w ) )
                return i;
        }
    }

    return -1;
}


void BRAID_PANEL::relayout()
{
    if( !m_scroll )
        return;

    m_scroll->FitInside();
    m_scroll->Layout();
    Layout();
}


void BRAID_PANEL::Sync( const PNS::BRAID_PLACER* aPlacer, const LAYER_LIST& aLayers )
{
    using KIND = BRAID_PARAM::KIND;

    const std::vector<BRAID_PARAM>& params = BraidParams();

    m_syncing = true;

    auto mmText =
            []( double aMm )
            {
                return wxString::FromCDouble( aMm, 3 );
            };

    for( int i = 0; i < (int) params.size(); i++ )
    {
        const BRAID_PARAM& param = params[i];
        ROW&               row = m_rows[i];
        const bool         enable = aPlacer && param.m_kind != KIND::DISABLED;

        for( wxWindow* w : std::initializer_list<wxWindow*>{ row.m_spin, row.m_text, row.m_slider,
                                                             row.m_check, row.m_choice,
                                                             row.m_reset } )
        {
            if( w && w->IsEnabled() != enable )
                w->Enable( enable );
        }

        // A row hidden from the panel has no controls
        if( !aPlacer || !param.m_get || !row.m_value )
            continue;

        const double value = param.m_get( *aPlacer );
        const double floor = param.m_floor ? param.m_floor( *aPlacer ) : param.m_min;

        switch( param.m_kind )
        {
        case KIND::LENGTH:
        {
            // Never overwrite a number being typed
            const bool typing = wxWindow::FindFocus() == row.m_text;

            if( !typing && value != m_shown[i] )
                row.m_binder->SetValue( fromMm( value ) );

            row.m_floorMm = param.m_floor ? floor : -1.0;
            break;
        }

        case KIND::COUNT:
        {
            const double low = std::max( param.m_min, floor );

            if( row.m_spin->GetMin() != low )
                row.m_spin->SetRange( low, std::max( low, param.m_max ) );

            // Never overwrite a number being typed
            const bool typing = wxWindow::FindFocus()
                                && ( wxWindow::FindFocus() == row.m_spin
                                     || wxWindow::FindFocus()->GetParent() == row.m_spin );

            if( !typing && value != m_shown[i] )
                row.m_spin->SetValue( value );

            break;
        }

        case KIND::SLIDER:
            if( value != m_shown[i] && m_runParam != i )
                row.m_slider->SetValue( KiROUND( value ) );

            row.m_value->SetLabel( wxString::Format( wxT( "%.0f %s" ), value, param.m_unit ) );
            break;

        case KIND::CHECK:
            row.m_check->SetValue( value != 0.0 );
            break;

        case KIND::LAYER:
        {
            std::vector<int> layers;

            for( const auto& [layer, layerName] : aLayers )
                layers.push_back( layer );

            if( layers != row.m_layers )
            {
                row.m_layers = layers;
                row.m_choice->Clear();

                for( const auto& [layer, layerName] : aLayers )
                    row.m_choice->Append( layerName );
            }

            auto it = std::find( row.m_layers.begin(), row.m_layers.end(), KiROUND( value ) );
            row.m_choice->SetSelection( it == row.m_layers.end()
                                                ? wxNOT_FOUND
                                                : (int) ( it - row.m_layers.begin() ) );

            if( m_viaType )
            {
                const PNS::BRAID_PLACER::LAYERS& l = aPlacer->BundleLayers();
                wxString                         text;

                switch( l.m_viaType )
                {
                case VIATYPE::BLIND:
                    text = wxString::Format( _( "blind vias %s-%s" ),
                                             aPlacer->LayerName( l.m_viaLayers.Start() ),
                                             aPlacer->LayerName( l.m_viaLayers.End() ) );
                    break;

                case VIATYPE::BURIED:
                    text = wxString::Format( _( "buried vias %s-%s" ),
                                             aPlacer->LayerName( l.m_viaLayers.Start() ),
                                             aPlacer->LayerName( l.m_viaLayers.End() ) );
                    break;

                default:
                    text = l.m_blindRefused ? _( "through vias (the rules forbid blind and "
                                                 "buried)" )
                                            : _( "through vias" );
                    break;
                }

                m_viaType->SetLabel( text );
            }

            break;
        }

        case KIND::CHOICE:
        {
            const int choice = KiROUND( value );

            if( choice >= 0 && choice < (int) row.m_choice->GetCount()
                && row.m_choice->GetSelection() != choice )
            {
                row.m_choice->SetSelection( choice );
            }

            break;
        }

        case KIND::DISABLED:
            if( value > 0.0 )
                row.m_value->SetLabel( param.m_unit == wxT( "mm" )
                                               ? PNS::BRAID_PLACER::LengthIn( m_frame->GetUserUnits(),
                                                                              fromMm( value ),
                                                                              3 )
                                               : mmText( value ) + wxT( " " ) + param.m_unit );

            break;
        }

        m_shown[i] = value;
    }

    m_syncing = false;

    // The floors in the frame's units; labels may have grown
    relabel();
    relayout();
}


void BRAID_PANEL::send( int aParam, BRAID_PANEL_CHANGE::PHASE aPhase, double aValue )
{
    BRAID_PANEL_CHANGE change;
    change.m_param = aParam;
    change.m_phase = aPhase;
    change.m_value = aValue;

    if( m_handler )
        m_handler( change );
}


void BRAID_PANEL::sendInRun( int aParam, double aValue )
{
    if( m_runParam != aParam )
    {
        endRun();
        m_runParam = aParam;
        send( aParam, BRAID_PANEL_CHANGE::PHASE::BEGIN );
    }

    send( aParam, BRAID_PANEL_CHANGE::PHASE::SET, aValue );
    m_runTimer.StartOnce( RUN_QUIET_MS );
}


void BRAID_PANEL::endRun()
{
    if( m_runParam < 0 )
        return;

    m_runTimer.Stop();

    const int param = m_runParam;
    m_runParam = -1;
    send( param, BRAID_PANEL_CHANGE::PHASE::END );
}


void BRAID_PANEL::onRunTimer( wxTimerEvent& aEvent )
{
    // A slider held still mid-drag is the same drag: one edit step
    if( m_runParam >= 0 && m_rows[m_runParam].m_slider && wxGetMouseState().LeftIsDown() )
    {
        m_runTimer.StartOnce( RUN_QUIET_MS );
        return;
    }

    endRun();
}


void BRAID_PANEL::giveBackFocus( bool aEvenFromText )
{
    wxWindow* focus = wxWindow::FindFocus();

    // Typing a number: leave the keys with it until Enter or Esc
    if( !aEvenFromText && focus
        && ( dynamic_cast<wxTextEntry*>( focus ) || dynamic_cast<wxSpinCtrlDouble*>( focus )
             || ( focus->GetParent()
                  && dynamic_cast<wxSpinCtrlDouble*>( focus->GetParent() ) ) ) )
    {
        return;
    }

    if( m_frame && m_frame->GetCanvas() )
    {
        // The board's window has the keyboard again
        m_frame->GetCanvas()->SetFocus();
    }
}


void BRAID_PANEL::onCharHook( wxKeyEvent& aEvent )
{
    wxWindow* focus = wxWindow::FindFocus();
    const bool typing = focus
                        && ( dynamic_cast<wxTextEntry*>( focus )
                             || dynamic_cast<wxSpinCtrlDouble*>( focus )
                             || ( focus->GetParent()
                                  && dynamic_cast<wxSpinCtrlDouble*>( focus->GetParent() ) ) );

    if( typing )
    {
        // Up and down step a length in the units shown, as one run (one edit step)
        const int key = aEvent.GetKeyCode();
        const int row = rowOf( focus );

        if( ( key == WXK_UP || key == WXK_DOWN ) && row >= 0 && m_rows[row].m_binder )
        {
            const EDA_UNITS units = m_frame ? m_frame->GetUserUnits() : EDA_UNITS::MM;
            long long       step = BraidLengthStep( units, BraidParams()[row].m_step );
            long long       value = m_rows[row].m_binder->GetValue();

            value = std::max( 0LL, value + ( key == WXK_UP ? step : -step ) );
            m_rows[row].m_binder->SetValue( value );
            sendLength( row, true );
            return;
        }

        // Esc leaves the number as it is and gives the keys back; everything else is typing
        if( aEvent.GetKeyCode() == WXK_ESCAPE )
        {
            endRun();
            giveBackFocus( true );
            return;
        }

        aEvent.Skip();
        return;
    }

    // Any other key is the board's: hotkeys keep working while the panel has the focus (and
    // while it floats, when key events do not reach the canvas on their own on macOS)
    BRAID_TRACE( wxT( "panel: key %d passed to the canvas" ), aEvent.GetKeyCode() );

    aEvent.SetEventType( wxEVT_CHAR );
    m_frame->GetCanvas()->OnEvent( aEvent );
    giveBackFocus( true );
}


