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

#include "pns_braid_bundle.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <limits>
#include <map>
#include <mutex>
#include <set>
#include <tuple>

#include <geometry/seg.h>
#include <math/box2.h>
#include <math/util.h>

#include "pns_braid_arcs.h"
#include "pns_braid_fan.h"

namespace PNS {

namespace {

/// Slack added to the pitch so rounding every vertex to the IU grid never eats the clearance.
constexpr int PITCH_HEADROOM = 10;

/// Points closer than this to the straight line through their neighbours are dropped.
constexpr int SIMPLIFY_TOLERANCE = 2;

/// Rounded corners are approximated by chords turning at most this much each.
constexpr double ARC_STEP = M_PI / 18.0;

/// Arclengths closer than this are the same place on the spine.
constexpr double S_EPSILON = 1e-6;

/// Distances to a polyline closer than this (IU) are a tie (arclengthOf()).
constexpr double ARCLENGTH_TIE = 1.0;

/// Obstacle probes look this many pitches ahead at a time before bisecting a blocked cell.
constexpr double PROBE_CELL_PITCHES = 2.0;

/// A net's back-layer stretches closer than this many pitches merge into one.
constexpr double MERGE_PITCHES = 4.0;

/// A detour shifts the bundle sideways by at most this many bundle widths.
constexpr double MAX_DEFLECT_WIDTHS = 3.0;

/// Stretches blocked on both layers closer than this many bundle widths are one obstacle.
constexpr double JOIN_DETOUR_WIDTHS = 2.0;

/// A detour hint's side wins unless the other side's shift is smaller by this many widths.
constexpr double DETOUR_HYSTERESIS_WIDTHS = 0.5;

/// Detours built and checked, at most, per shift tried at one obstacle.
constexpr int MAX_CHECKS_PER_SHIFT = 2;

/// Loops cut from a spine coming back on itself, at most, before it goes straight.
constexpr int MAX_LOOP_CUTS = 8;

/// A stage window's lane motion is drawn in at most this many chords.
constexpr int MAX_WINDOW_STEPS = 64;

/// How much shorter than its corners need a segment may be (IU): rounding's slack.
constexpr double FIT_SLACK = 0.5;

/// The steepest a detour leaves and rejoins its straight.
constexpr double MAX_RAMP_ANGLE = M_PI / 6.0;

/// Below this a detour's ramp is too shallow to be worth it.
constexpr double MIN_RAMP_ANGLE = M_PI / 90.0;

/// Times the spreads are laid out again, at most, before the bundle goes to one pitch.
constexpr int MAX_SETTLE_ROUNDS = 6;

/// What a spread's ramp keeps beyond the spacing (IU): rounding to the grid and simplify()'s
/// tolerance, on both lanes of a pair.
constexpr double RAMP_MARGIN = 2.0 * ( SIMPLIFY_TOLERANCE + 1.0 );

/// Peel-offs: same-side exits this many track pitches apart, unless the params say otherwise.
constexpr double PEEL_PITCHES = 3.0;

/// (hero finding 8) A corner's arc is at least this many bundle widths long where the straights
/// either side have the room (roundPath()): no gentle bend shows as a corner.
constexpr double GENTLE_ARC_WIDTHS = 1.0;

/// (hero finding 4) A corner counts for at least this share of its arclength in a ramp's
/// length (rampU()); a tighter one is crossed by a ramp that much longer.
constexpr double MIN_RAMP_WEIGHT = 0.05;

/// (hero finding 4) ... and at most this share of 1 - H / R: the lanes' arcs are fitted to their
/// chords within the chord error, and a ramp over a corner keeps a margin for that.
constexpr double CORNER_RAMP_SHARE = 0.3;

/// (hero finding 4) A moving lane on a corner is fitted to this fraction of the chord error.
constexpr int CORNER_FIT_SHARE = 64;

/// The spine handed to BRAID_EXITS is sampled every this many track pitches, at fixed
/// arclengths from its start (an edit near the end moves no sample before it)...
constexpr double EXIT_SAMPLE_PITCHES = 0.5;

/// ...and at most this many times.
constexpr int MAX_EXIT_SAMPLES = 8000;

/// An exit inside an underpass, its pad not on the back layer, is pushed past it at most this
/// many times per schedule.
constexpr int MAX_EXIT_PUSHES = 3;


VECTOR2D unit( const VECTOR2D& aV )
{
    double n = aV.EuclideanNorm();
    return n > 0.0 ? aV / n : VECTOR2D( 0, 0 );
}


VECTOR2D leftNormal( const VECTOR2D& aT )
{
    return VECTOR2D( -aT.y, aT.x );
}


double cross( const VECTOR2D& aA, const VECTOR2D& aB )
{
    return aA.x * aB.y - aA.y * aB.x;
}


VECTOR2D rotate( const VECTOR2D& aV, double aAngle )
{
    double c = std::cos( aAngle );
    double s = std::sin( aAngle );
    return VECTOR2D( aV.x * c - aV.y * s, aV.x * s + aV.y * c );
}


double smoothstep( double aU )
{
    if( aU <= 0.0 )
        return 0.0;

    if( aU >= 1.0 )
        return 1.0;

    return aU * aU * ( 3.0 - 2.0 * aU );
}


VECTOR2I toGrid( const VECTOR2D& aP )
{
    return VECTOR2I( KiROUND( aP.x ), KiROUND( aP.y ) );
}


/**
 * Drop repeated points and points that lie within SIMPLIFY_TOLERANCE of the straight segment
 * that replaces them; the ends stay.
 */
std::vector<VECTOR2I> simplify( const std::vector<VECTOR2I>& aPts )
{
    std::vector<VECTOR2I> pts;

    for( const VECTOR2I& p : aPts )
    {
        if( pts.empty() || pts.back() != p )
            pts.push_back( p );
    }

    if( pts.size() < 3 )
        return pts;

    std::vector<VECTOR2I> out = { pts.front() };
    size_t                anchor = 0;

    for( size_t i = 1; i + 1 < pts.size(); i++ )
    {
        SEG  chord( pts[anchor], pts[i + 1] );
        bool straight = true;

        for( size_t k = anchor + 1; k <= i && straight; k++ )
            straight = chord.Distance( pts[k] ) <= SIMPLIFY_TOLERANCE;

        if( !straight )
        {
            out.push_back( pts[i] );
            anchor = i;
        }
    }

    out.push_back( pts.back() );
    return out;
}


SHAPE_LINE_CHAIN chainOf( const std::vector<VECTOR2I>& aPts )
{
    SHAPE_LINE_CHAIN chain;

    for( const VECTOR2I& p : aPts )
        chain.Append( p );

    return chain;
}


/**
 * Where a spread's ramp is sampled, from 0 at its tight end to 1 at its spread end: the copper
 * and the probes are chords between these.  Fine near the tight end, where the lanes have next
 * to no room to slope (the track pitch is the spacing and a rounding margin): doubling from
 * 1/256 to a half.  Elsewhere as fine as the chord error asks for the outermost lane, which moves
 * aShift sideways along the ramp: a smoothstep's chord from u to u + du strays from it by at
 * most aShift * 6 |1 - 2u| du^2 / 8, whatever the ramp's length.
 */
std::vector<double> rampGrid( double aShift, int aChordError )
{
    static std::mutex                                       lock;
    static std::map<std::pair<long long, int>, std::vector<double>> memo;
    const std::pair<long long, int> key( std::llround( aShift ), aChordError );

    {
        std::lock_guard<std::mutex> guard( lock );

        if( auto it = memo.find( key ); it != memo.end() )
            return it->second;
    }

    std::vector<double> u = { 0.0 };

    for( double v = 1.0 / 256.0; v < 0.5; v *= 2.0 )
        u.push_back( v );

    for( int k = 2; k <= 4; k++ )
        u.push_back( k / 4.0 );

    const double shift = std::max( 0.0, (double) key.first );
    const double error = std::max( 1, aChordError );

    // Between those, each step as long as the error allows, the curvature taken at its worst
    // over the step
    if( shift > error )
    {
        double at = 0.0;

        while( at < 1.0 )
        {
            double du = 0.25;

            for( int k = 0; k < 8; k++ )
            {
                const double worst = std::max( std::abs( 1.0 - 2.0 * at ),
                                               std::abs( 1.0 - 2.0 * std::min( 1.0, at + du ) ) );
                const double fits = std::sqrt( 8.0 * error / ( 6.0 * shift * std::max( worst, 1e-3 ) ) );

                if( fits >= du )
                    break;

                du = fits;
            }

            at = std::min( 1.0, at + du );
            u.push_back( at );
        }
    }

    std::sort( u.begin(), u.end() );
    u.erase( std::unique( u.begin(), u.end(),
                          []( double aA, double aB ) { return aB - aA < 1e-9; } ),
             u.end() );

    std::lock_guard<std::mutex> guard( lock );

    if( memo.size() > 256 )
        memo.clear();

    memo.emplace( key, u );
    return u;
}


/// Distance between segments aA0-aA1 and aB0-aB1, which do not cross.
double segmentDistance( const VECTOR2D& aA0, const VECTOR2D& aA1, const VECTOR2D& aB0,
                        const VECTOR2D& aB1 )
{
    auto toSeg =
            []( const VECTOR2D& aP, const VECTOR2D& aS0, const VECTOR2D& aS1 )
            {
                const VECTOR2D d = aS1 - aS0;
                const double   len2 = d.Dot( d );
                const double   t = len2 > 0.0 ? std::clamp( ( aP - aS0 ).Dot( d ) / len2, 0.0, 1.0 )
                                              : 0.0;

                return ( aS0 + d * t - aP ).EuclideanNorm();
            };

    return std::min( { toSeg( aA0, aB0, aB1 ), toSeg( aA1, aB0, aB1 ), toSeg( aB0, aA0, aA1 ),
                       toSeg( aB1, aA0, aA1 ) } );
}


/**
 * How long a ramp from aTight to aSpread pitch must be for aLanes lanes: the shortest along
 * which the chords the copper is made of (rampGrid()) keep every two neighbouring lanes the
 * spacing aSpacing apart, and a margin, and the outermost lanes never slope more than
 * aMaxSlope.  The stage motion's slope rule, checked on the copper itself: the worst pair is the
 * outermost one, its inner lane sloping toward where its outer one was.  Worked out once per
 * size.
 */
double rampLength( int aTight, int aSpread, int aSpacing, int aLanes, double aMaxSlope,
                   int aChordError )
{
    if( aSpread <= aTight || aLanes < 2 )
        return 0.0;

    aMaxSlope = std::max( aMaxSlope, 1e-3 );

    static std::mutex                                               lock;
    static std::map<std::tuple<int, int, int, int, double, int>, double> memo;
    const std::tuple<int, int, int, int, double, int> key( aTight, aSpread, aSpacing, aLanes,
                                                           aMaxSlope, aChordError );

    {
        std::lock_guard<std::mutex> guard( lock );

        if( auto it = memo.find( key ); it != memo.end() )
            return it->second;
    }

    const double              outer = ( aLanes - 1 ) / 2.0;
    const double              delta = aSpread - aTight;
    const double              need = aSpacing + RAMP_MARGIN;
    const std::vector<double> grid = rampGrid( outer * delta, aChordError );

    // Lane aC across a ramp of length aT on a straight, with a stretch held at each end
    auto lane =
            [&]( double aC, double aT )
            {
                std::vector<VECTOR2D> pts = { VECTOR2D( -aT, aC * aTight ) };

                for( double u : grid )
                    pts.emplace_back( u * aT, aC * ( aTight + delta * smoothstep( u ) ) );

                pts.emplace_back( 2.0 * aT, aC * aSpread );
                return pts;
            };

    auto clear =
            [&]( double aT )
            {
                const std::vector<VECTOR2D> a = lane( outer - 1.0, aT );
                const std::vector<VECTOR2D> b = lane( outer, aT );

                for( size_t i = 0; i + 1 < a.size(); i++ )
                {
                    for( size_t j = 0; j + 1 < b.size(); j++ )
                    {
                        if( segmentDistance( a[i], a[i + 1], b[j], b[j + 1] ) < need )
                            return false;
                    }
                }

                return true;
            };

    // Smoothstep's steepest slope is 1.5 times the average: no steeper than aMaxSlope
    double lo = 1.5 * outer * delta / aMaxSlope;
    double hi = std::max( lo, 1.0 );

    for( int k = 0; k < 40 && !clear( hi ); k++ )
    {
        lo = hi;
        hi *= 2.0;
    }

    if( clear( lo ) )
    {
        hi = lo;
    }
    else
    {
        while( hi - lo > 100.0 )
        {
            const double mid = ( lo + hi ) / 2.0;

            if( clear( mid ) )
                hi = mid;
            else
                lo = mid;
        }
    }

    const double length = std::ceil( hi );

    std::lock_guard<std::mutex> guard( lock );
    memo.emplace( key, length );
    return length;
}


/// Phases of a build, for BRAID_BUNDLE::SetProfiling().  Times include what a phase calls.
enum PHASE
{
    PH_BUILD,           ///< A whole bundle, the second builds below included
    PH_SPREAD_ENDS,     ///< The second build with the lanes spread at an end for the fans
    PH_UNIFORM,         ///< The build at one pitch the spreads fall back to
    PH_FAN_ROOM,        ///< The build without the fans' room cut back at an end
    PH_SHAPE,           ///< Fitted, loops cut, detours found, probed (per pitch tried)
    PH_DETOUR,
    PH_GEOMETRY,        ///< Rounded, probed, underpasses found
    PH_PROBE_CELLS,     ///< probeObstacles
    PH_UNDERPASSES,
    PH_SETTLE,
    PH_SETTLE_ROUND,    ///< A settle round's new geometry for its spreads
    PH_WINDOWS,
    PH_RUNS,
    PH_FANS,
    PH_TRIM,            ///< Cutting the spine back for the fans
    PH_PLAN,
    PH_BUILD_AT,        ///< One build at given spread ends
    PH_TRACK_PROBE,     ///< The callbacks themselves
    PH_VIA_PROBE,
    PH_FAN_PROBE,
    PH_FAN_WALK,
    PH_EXITS,           ///< Peel-offs: the exits scheduled, the stages and probes again
    PH_PEELS,           ///< Peel-offs: each leaving net's peel to its pad
    PH_ARCS,            ///< The copper as arcs and lines (BRAID_FAN_PARAMS::m_arcs)
    PH_COUNT
};

const char* const PHASE_NAMES[PH_COUNT] = {
    "build", "  spread ends build", "  uniform build", "  fan room build", "  shape", "  detours",
    "  geometry", "  probe cells", "  underpasses", "  settle", "    settle round geometry", "  windows",
    "  runs", "  fans", "  trim", "  plan", "  buildAt", "track probes", "via probes",
    "fan probes", "fan walks", "  exits", "  peels", "  arcs"
};

struct PROFILE
{
    bool   m_on = false;
    double m_ms[PH_COUNT] = {};
    long   m_calls[PH_COUNT] = {};
    long   m_probes[PH_COUNT] = {};   ///< Probes made inside the phase
    long   m_probeCount = 0;
    long   m_slowCount = 0;           ///< Probes that took long: the cache missed
    long   m_slow[PH_COUNT] = {};
};

PROFILE g_profile;


/// Times a phase while profiling is on; nothing otherwise.
class PHASE_TIMER
{
public:
    explicit PHASE_TIMER( PHASE aPhase ) :
            m_phase( aPhase ),
            m_on( g_profile.m_on )
    {
        if( m_on )
        {
            m_probes = g_profile.m_probeCount;
            m_slowAt = g_profile.m_slowCount;
            m_t0 = std::chrono::steady_clock::now();
        }
    }

    ~PHASE_TIMER()
    {
        if( !m_on )
            return;

        g_profile.m_ms[m_phase] += std::chrono::duration<double, std::milli>(
                                           std::chrono::steady_clock::now() - m_t0 ).count();
        g_profile.m_calls[m_phase]++;
        g_profile.m_probes[m_phase] += g_profile.m_probeCount - m_probes;
        g_profile.m_slow[m_phase] += g_profile.m_slowCount - m_slowAt;
    }

private:
    PHASE                                 m_phase;
    bool                                  m_on;
    long                                  m_probes = 0;
    long                                  m_slowAt = 0;
    std::chrono::steady_clock::time_point m_t0;
};


/// aF timed as phase aPhase, each call a probe.
template <typename RET, typename... ARGS>
std::function<RET( ARGS... )> timed( PHASE aPhase, std::function<RET( ARGS... )> aF )
{
    if( !aF )
        return aF;

    return [aPhase, aF]( ARGS... aArgs )
           {
               g_profile.m_probeCount++;

               const auto t0 = std::chrono::steady_clock::now();
               PHASE_TIMER timer( aPhase );
               RET         hit = aF( aArgs... );

               // A cached answer takes well under a microsecond; one asked of the world more
               if( std::chrono::steady_clock::now() - t0 > std::chrono::microseconds( 2 ) )
                   g_profile.m_slowCount++;

               return hit;
           };
}

} // namespace


void BRAID_BUNDLE::SetProfiling( bool aOn )
{
    g_profile.m_on = aOn;
}


void BRAID_BUNDLE::ResetProfile()
{
    const bool on = g_profile.m_on;

    g_profile = PROFILE();
    g_profile.m_on = on;
}


std::string BRAID_BUNDLE::ProfileText()
{
    std::string out;
    char        line[160];

    snprintf( line, sizeof( line ), "%-26s %10s %8s %10s %9s %9s\n", "phase", "ms", "calls",
              "ms/call", "probes", "slow" );
    out += line;

    for( int p = 0; p < PH_COUNT; p++ )
    {
        if( g_profile.m_calls[p] == 0 )
            continue;

        snprintf( line, sizeof( line ), "%-26s %10.2f %8ld %10.4f %9ld %9ld\n", PHASE_NAMES[p],
                  g_profile.m_ms[p], g_profile.m_calls[p],
                  g_profile.m_ms[p] / g_profile.m_calls[p], g_profile.m_probes[p],
                  g_profile.m_slow[p] );
        out += line;
    }

    return out;
}




BRAID_BUNDLE::BRAID_BUNDLE( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                            const std::vector<VECTOR2I>& aSpine, const PARAMS& aParams ) :
        m_params( aParams ),
        m_valid( false ),
        m_fits( false ),
        m_lanes( 0 ),
        m_pitch( 0 ),
        m_tight( 0 ),
        m_uniform( aParams.m_uniformPitch ),
        m_settled( true ),
        m_laneGap( 0 ),
        m_laneGapRaised( false ),
        m_ramp( 0.0 ),
        m_viaReach( 0.0 ),
        m_radius( 0.0 ),
        m_length( 0.0 ),
        m_runway( 0.0 ),
        m_lead( 0.0 ),
        m_step( 1.0 ),
        m_probes( 0 ),
        m_ignoreObstacles( false ),
        m_overrun( 0.0 )
{
    // The second builds inside build() are bundles too, their callbacks already timed
    static thread_local int depth = 0;

    if( g_profile.m_on && depth == 0 )
    {
        m_params.m_trackBlocked = timed( PH_TRACK_PROBE, m_params.m_trackBlocked );
        m_params.m_viaBlocked = timed( PH_VIA_PROBE, m_params.m_viaBlocked );
        m_params.m_fanTrackBlocked = timed( PH_FAN_PROBE, m_params.m_fanTrackBlocked );
        m_params.m_fanViaBlocked = timed( PH_FAN_PROBE, m_params.m_fanViaBlocked );
        m_params.m_fanWalk = timed( PH_FAN_WALK, m_params.m_fanWalk );
    }

    depth++;

    {
        PHASE_TIMER timer( PH_BUILD );
        build( aStart, aEnd, aSpine );

        if( depth == 1 )
            facingRows( aStart, aEnd );

        if( depth == 1 && m_valid && m_params.m_fan.m_arcs )
            arcify( aStart, aEnd );
    }

    depth--;
}


void BRAID_BUNDLE::facingRows( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd )
{
    m_directWhy = DIRECT_WHY();

    if( !m_valid || !m_plan || !m_params.m_fan.m_facingRows || aStart.size() < 2 )
        return;

    // Only where the body has no room for its fans
    int bodyConnected = 0;

    for( const RUN& run : m_runs )
        bodyConnected += run.m_startFan != FAN_HOW::NONE && run.m_endFan != FAN_HOW::NONE;

    if( !m_cramped[0] && !m_cramped[1] && bodyConnected == (int) m_runs.size() )
        return;

    // (trial 2, finding 4) From here on, a refusal is said (DirectWhy())
    auto refuse =
            [&]( DIRECT_REFUSAL aKind, int aNet = -1 )
            {
                m_directWhy.m_kind = aKind;
                m_directWhy.m_net = aNet;
            };

    if( m_plan->StageCount() > 0 )
    {
        refuse( DIRECT_REFUSAL::STAGES );
        m_directWhy.m_count = m_plan->StageCount();
        return;
    }

    if( !m_exits.empty() )
        return refuse( DIRECT_REFUSAL::PEELS );

    auto centre =
            []( const std::vector<PAD_END>& aPads )
            {
                VECTOR2D c( 0, 0 );

                for( const PAD_END& pad : aPads )
                    c += VECTOR2D( pad.m_pos ) / (double) aPads.size();

                return c;
            };

    const VECTOR2D from = centre( aStart );
    const VECTOR2D to = centre( aEnd );

    if( ( to - from ).EuclideanNorm() < 1.0 )
        return;

    const VECTOR2D out = ( to - from ) / ( to - from ).EuclideanNorm();
    const VECTOR2D left( -out.y, out.x );
    const double   escape = m_params.m_trackWidth / 2.0 + m_params.m_clearance
                          + std::max( 0, m_params.m_fan.m_padRun );

    struct NET
    {
        int      m_net;
        VECTOR2D m_startExit;
        VECTOR2D m_endExit;
        VECTOR2I m_startPad;
        VECTOR2I m_endPad;
    };

    std::vector<NET> nets;

    for( const PAD_END& s : aStart )
    {
        for( const PAD_END& e : aEnd )
        {
            if( e.m_net != s.m_net )
                continue;

            // Each pad's way out toward the other row, its run straight out of it (ExitOf()
            // takes the way out of the body toward the pad: away from the other row)
            // A round or square pad at the end comes in parallel to the start pad's run
            const VECTOR2D sx = BRAID_FAN::ExitOf( s, to - VECTOR2D( s.m_pos ), -out );
            const VECTOR2D ex = BRAID_FAN::ExitOf( e, from - VECTOR2D( e.m_pos ), sx );

            // Rows facing: each pad leaves toward the other row
            if( !s.m_onFront || !e.m_onFront )
                return refuse( DIRECT_REFUSAL::OFF_FRONT, s.m_net );

            if( sx.Dot( out ) < 0.7 || ex.Dot( -out ) < 0.7 )
            {
                refuse( DIRECT_REFUSAL::NOT_FACING, s.m_net );
                m_directWhy.m_angle = std::acos( std::clamp( std::min( sx.Dot( out ), ex.Dot( -out ) ),
                                                             -1.0, 1.0 ) ) * 180.0 / M_PI;
                return;
            }

            nets.push_back( { s.m_net,
                              VECTOR2D( s.m_pos ) + sx * ( BRAID_FAN::PadExtent( s, sx ) + escape ),
                              VECTOR2D( e.m_pos ) + ex * ( BRAID_FAN::PadExtent( e, ex ) + escape ),
                              s.m_pos, e.m_pos } );
        }
    }

    if( nets.size() != aStart.size() )
        return refuse( DIRECT_REFUSAL::UNPAIRED );

    // The same order across at both ends, or no nested curves
    std::sort( nets.begin(), nets.end(),
               [&]( const NET& aA, const NET& aB )
               {
                   return aA.m_startExit.Dot( left ) < aB.m_startExit.Dot( left );
               } );

    for( size_t i = 1; i < nets.size(); i++ )
    {
        if( nets[i].m_endExit.Dot( left ) <= nets[i - 1].m_endExit.Dot( left ) )
            return refuse( DIRECT_REFUSAL::ORDER );
    }

    // The delta from row to row: leaving the start row along its pads' way out, arriving along
    // the end row's way in, every net an offset of the centre curve blending from its start
    // exit's to its end exit's
    const PAD_END& firstStart = *std::find_if( aStart.begin(), aStart.end(),
                                               [&]( const PAD_END& aP )
                                               {
                                                   return aP.m_net == nets.front().m_net;
                                               } );
    const PAD_END& firstEnd = *std::find_if( aEnd.begin(), aEnd.end(),
                                             [&]( const PAD_END& aP )
                                             {
                                                 return aP.m_net == nets.front().m_net;
                                             } );
    const VECTOR2D leave = BRAID_FAN::ExitOf( firstStart, to - VECTOR2D( firstStart.m_pos ), -out );
    const VECTOR2D arrive = -BRAID_FAN::ExitOf( firstEnd, from - VECTOR2D( firstEnd.m_pos ), leave );

    VECTOR2D origin( 0, 0 );
    VECTOR2D end( 0, 0 );

    for( const NET& net : nets )
    {
        origin += net.m_startExit / (double) nets.size();
        end += net.m_endExit / (double) nets.size();
    }

    if( ( end - origin ).Dot( leave ) < m_params.m_trackWidth + m_params.m_clearance )
        return refuse( DIRECT_REFUSAL::TOO_CLOSE );

    // Each net's own curve, tangent to its pads' runs at both ends: where the rows are shifted
    // alike the curves are copies of each other, nested at the rows' pitch (offsets of one
    // curve would fold on its inside)
    std::vector<std::vector<VECTOR2D>> curves;

    for( const NET& net : nets )
    {
        curves.push_back( BRAID_FAN::DeltaCurves( m_params.m_fan, BRAID_FAN::MinRadius( m_params ),
                                                  net.m_startExit, leave, net.m_endExit, arrive,
                                                  { 0.0 }, { 0.0 } )[0] );
    }

    // Each net's piece: out of its pad, the curve, into the other; clean of the pads and the
    // board, a spacing from its neighbours'
    BRAID_FAN fan( m_params, origin, out );

    for( const std::vector<PAD_END>* list : { &aStart, &aEnd } )
    {
        for( const PAD_END& pad : *list )
            fan.AddPad( pad );
    }

    std::map<int, PIECE>  pieces;
    std::vector<VECTOR2D> last;

    for( size_t i = 0; i < nets.size(); i++ )
    {
        if( curves[i].empty() )
        {
            last.clear();
            continue;
        }

        std::vector<VECTOR2D> pts = { VECTOR2D( nets[i].m_startPad ), nets[i].m_startExit };

        for( size_t k = 1; k + 1 < curves[i].size(); k++ )
            pts.push_back( curves[i][k] );

        pts.push_back( nets[i].m_endExit );
        pts.push_back( VECTOR2D( nets[i].m_endPad ) );

        PIECE piece;
        piece.m_kind = PIECE_KIND::TRACK;
        piece.m_layer = m_params.m_frontLayer;
        piece.m_fan = true;

        for( const VECTOR2D& q : pts )
        {
            const VECTOR2I g( KiROUND( q.x ), KiROUND( q.y ) );

            if( piece.m_line.PointCount() == 0 || piece.m_line.CLastPoint() != g )
                piece.m_line.Append( g );
        }

        piece.m_line.Simplify();

        bool spaced = true;

        if( !last.empty() )
        {
            for( int k = 0; k < piece.m_line.SegmentCount() && spaced; k++ )
            {
                const SEG a = piece.m_line.CSegment( k );

                for( size_t j = 0; j + 1 < last.size() && spaced; j++ )
                {
                    const SEG b( VECTOR2I( KiROUND( last[j].x ), KiROUND( last[j].y ) ),
                                 VECTOR2I( KiROUND( last[j + 1].x ), KiROUND( last[j + 1].y ) ) );
                    spaced = a.Distance( b ) >= m_params.m_trackWidth + m_params.m_clearance;
                }
            }
        }

        const bool clear = spaced && fan.Clear( { piece }, nets[i].m_net );

        // What blocks the first curve that does not come clear: the board's copper (the probe
        // says where), else the pads or its neighbour
        if( !clear && m_directWhy.m_blocked++ == 0 )
        {
            refuse( DIRECT_REFUSAL::BLOCKED, nets[i].m_net );

            for( int k = 0; k < piece.m_line.SegmentCount() && m_params.m_fanTrackBlocked; k++ )
            {
                if( m_params.m_fanTrackBlocked( piece.m_line.CSegment( k ), piece.m_layer,
                                                nets[i].m_net ) )
                {
                    m_directWhy.m_seg = piece.m_line.CSegment( k );
                    m_directWhy.m_layer = piece.m_layer;
                    m_directWhy.m_other = true;
                    break;
                }
            }
        }

        if( clear )
        {
            last.clear();

            for( int k = 0; k < piece.m_line.PointCount(); k++ )
                last.emplace_back( piece.m_line.CPoint( k ) );

            pieces[nets[i].m_net] = piece;
        }
        else
        {
            last.clear();
        }
    }

    // Every net, and more than the body connects
    if( pieces.size() != nets.size() )
        return;

    // (hero finding 8) A tie goes pad to pad when the body needs vias for it: no vias at all
    int bodyVias = 0;

    for( const RUN& run : m_runs )
    {
        for( const PIECE& piece : run.m_pieces )
            bodyVias += piece.m_kind == PIECE_KIND::VIA ? 1 : 0;
    }

    if( (int) pieces.size() < bodyConnected
        || ( (int) pieces.size() == bodyConnected && bodyVias == 0 ) )
    {
        refuse( DIRECT_REFUSAL::NO_BETTER );
        m_directWhy.m_count = (int) pieces.size();
        return;
    }

    m_directWhy = DIRECT_WHY();

    // No body: one curve each.  The fans built for the body are not these: none to reuse
    m_direct = true;

    for( int e = 0; e < 2; e++ )
    {
        m_fanPieces[e].clear();
        m_fanHow[e].clear();
        m_fanKey[e] = 0;
        m_viaFanRows[e] = 0;
    }

    m_fanGaps.clear();

    for( RUN& run : m_runs )
    {
        run.m_pieces.clear();
        run.m_backSpans.clear();
        run.m_bodyStart = run.m_startPad;
        run.m_bodyEnd = run.m_startPad;

        run.m_pieces = { pieces[run.m_net] };
        run.m_startFan = FAN_HOW::STRAIGHT;
        run.m_endFan = FAN_HOW::STRAIGHT;
    }

    // The body's problems were its own
    m_problems.erase( std::remove_if( m_problems.begin(), m_problems.end(),
                                      []( const PROBLEM& aP )
                                      {
                                          return aP.m_kind == PROBLEM_KIND::FAN_ROOM;
                                      } ),
                      m_problems.end() );

    m_cramped[0] = m_cramped[1] = false;
    m_fits = m_problems.empty();
}


BRAID_BUNDLE::~BRAID_BUNDLE() = default;


BRAID_BUNDLE& BRAID_BUNDLE::operator=( BRAID_BUNDLE&& aOther ) = default;


const BRAID_BUNDLE::RUN* BRAID_BUNDLE::RunOf( int aNet ) const
{
    for( const RUN& run : m_runs )
    {
        if( run.m_net == aNet )
            return &run;
    }

    return nullptr;
}


const char* BRAID_BUNDLE::ProblemName( PROBLEM_KIND aKind )
{
    switch( aKind )
    {
    case PROBLEM_KIND::CORNER:       return "turn too tight: cut";
    case PROBLEM_KIND::SQUEEZED:     return "stages squeezed";
    case PROBLEM_KIND::BLOCKED_BOTH: return "blocked on both layers";
    case PROBLEM_KIND::NO_VIA_SPOT:  return "no via spot for an underpass";
    case PROBLEM_KIND::OVERRUN:      return "stages run past the spine's end";
    case PROBLEM_KIND::FAN_ROOM:     return "too close to the pads for a clean fan";
    case PROBLEM_KIND::UNSETTLED:    return "lanes not spread at the vias";
    }

    return "";
}


const std::vector<BRAID_BUNDLE::SPAN>& BRAID_BUNDLE::Blocked( int aLayer ) const
{
    return aLayer == m_params.m_backLayer ? m_blockedBack : m_blockedFront;
}


VECTOR2I BRAID_BUNDLE::PointAt( double aS, double aOffset ) const
{
    if( m_sp.m_pts.size() < 2 )
        return VECTOR2I();

    return toGrid( pointAt( aS, aOffset ) );
}


SHAPE_LINE_CHAIN BRAID_BUNDLE::LaneLine( int aNet, double aS0, double aS1 ) const
{
    SHAPE_LINE_CHAIN chain;

    if( m_sp.m_pts.size() < 2 || !m_plan )
        return chain;

    auto lanePoint =
            [&]( double aS )
            {
                return toGrid( pointAt( aS, offsetOf( laneAt( aNet, aS ), aS ) ) );
            };

    std::vector<double> samples = m_sp.m_cum;

    for( double s : rampSamples() )
        samples.push_back( s );

    std::sort( samples.begin(), samples.end() );

    chain.Append( lanePoint( aS0 ) );

    for( double s : samples )
    {
        if( s > aS0 + S_EPSILON && s < aS1 - S_EPSILON )
            chain.Append( lanePoint( s ) );
    }

    chain.Append( lanePoint( aS1 ) );
    return chain;
}


double BRAID_BUNDLE::StageNudge( int aStage ) const
{
    for( size_t k = 0; k < m_windows.size() && k < m_baseWindows.size(); k++ )
    {
        if( m_windows[k].m_stage == aStage )
            return m_windows[k].m_s0 - m_baseWindows[k].m_s0;
    }

    return 0.0;
}


double BRAID_BUNDLE::ArclengthAt( const VECTOR2I& aP, double* aDistance ) const
{
    return m_sp.ArclengthAt( VECTOR2D( aP ), aDistance );
}


double BRAID_BUNDLE::PATH::ArclengthAt( const VECTOR2D& aP, double* aDistance ) const
{
    double best = std::numeric_limits<double>::max();
    double at = 0.0;

    for( size_t j = 0; j < m_tangent.size(); j++ )
    {
        const double len = m_cum[j + 1] - m_cum[j];
        const double u = std::clamp( ( aP - m_pts[j] ).Dot( m_tangent[j] ), 0.0, len );
        const double d = ( m_pts[j] + m_tangent[j] * u - aP ).EuclideanNorm();

        if( d < best )
        {
            best = d;
            at = m_cum[j] + u;
        }
    }

    if( aDistance )
        *aDistance = best;

    return at;
}


void BRAID_BUNDLE::lineBounds( const VECTOR2D& aA, const VECTOR2D& aT, double aLength,
                               double aCoarse, std::vector<double>& aOut ) const
{
    // Distances from aA where the line coordinate (from the foot of the origin on the line) is
    // a whole number of coarse steps.  They depend on the line, not on where the stretch of it
    // starts, so a stretch that only got longer or shorter cuts the same cells as before.  A
    // cut within a step of either end is left out: no sliver cells.
    const double u0 = aA.Dot( aT );

    for( double k = std::ceil( ( u0 + m_step ) / aCoarse ); ; k++ )
    {
        const double d = k * aCoarse - u0;

        if( d >= aLength - m_step )
            break;

        aOut.push_back( d );
    }
}


void BRAID_BUNDLE::addProblem( PROBLEM_KIND aKind, double aS0, double aS1 )
{
    m_problems.push_back( { aKind, aS0, aS1 } );
    m_fits = false;
}


bool BRAID_BUNDLE::overlaps( const std::vector<SPAN>& aSpans, double aA, double aB ) const
{
    for( const SPAN& span : aSpans )
    {
        if( span.m_s0 <= aB && span.m_s1 >= aA )
            return true;
    }

    return false;
}


int BRAID_BUNDLE::ViaCount() const
{
    int count = 0;

    for( const RUN& run : m_runs )
    {
        for( const PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PIECE_KIND::VIA )
                count++;
        }
    }

    return count;
}


int BRAID_BUNDLE::FanHops() const
{
    int count = 0;

    for( const RUN& run : m_runs )
        count += ( run.m_startFan == FAN_HOW::HOP ) + ( run.m_endFan == FAN_HOW::HOP );

    return count;
}


int BRAID_BUNDLE::ViaFanVias() const
{
    int count = 0;

    for( int end = 0; end < 2; end++ )
    {
        for( const auto& [net, pieces] : m_fanPieces[end] )
        {
            for( const PIECE& piece : pieces )
                count += piece.m_kind == PIECE_KIND::VIA;
        }
    }

    return count;
}


int BRAID_BUNDLE::FanWalks() const
{
    int count = 0;

    for( const RUN& run : m_runs )
        count += ( run.m_startFan == FAN_HOW::WALKED ) + ( run.m_endFan == FAN_HOW::WALKED );

    return count;
}


int BRAID_BUNDLE::ViasSaved() const
{
    int count = 0;

    for( const RUN& run : m_runs )
        count += run.m_endFan == FAN_HOW::DOWN;

    return count;
}


namespace {

/// Arclength along aPts at each of its vertices.
std::vector<double> arclengths( const std::vector<VECTOR2D>& aPts )
{
    std::vector<double> cum = { 0.0 };

    for( size_t i = 0; i + 1 < aPts.size(); i++ )
        cum.push_back( cum.back() + ( aPts[i + 1] - aPts[i] ).EuclideanNorm() );

    return cum;
}


/// The arclength along aPts (aCum its arclengths) of its point nearest aP.
double arclengthOf( const std::vector<VECTOR2D>& aPts, const std::vector<double>& aCum,
                    const VECTOR2D& aP )
{
    double best = std::numeric_limits<double>::max();
    double at = 0.0;

    for( size_t i = 0; i + 1 < aPts.size(); i++ )
    {
        const double   len = aCum[i + 1] - aCum[i];
        const VECTOR2D t = unit( aPts[i + 1] - aPts[i] );
        const double   u = std::clamp( ( aP - aPts[i] ).Dot( t ), 0.0, len );
        const double   d = ( aPts[i] + t * u - aP ).EuclideanNorm();

        // A point as near two segments as makes no difference (a corner's middle) goes on the
        // earlier: which is nearer by a hair there would follow the rounding of where the
        // polyline starts, a far edit away
        if( d < best - ARCLENGTH_TIE )
        {
            best = d;
            at = aCum[i] + u;
        }
    }

    return at;
}


/// The segment arclength aC lies on, by the arclengths aCum of its polyline.
int segmentAt( const std::vector<double>& aCum, double aC )
{
    int i = (int) ( std::upper_bound( aCum.begin(), aCum.end(), aC ) - aCum.begin() ) - 1;

    return std::clamp( i, 0, (int) aCum.size() - 2 );
}


/// The turn at vertex aI of aPts, 0 to pi.
double turnAt( const std::vector<VECTOR2D>& aPts, size_t aI )
{
    const VECTOR2D tin = unit( aPts[aI] - aPts[aI - 1] );
    const VECTOR2D tout = unit( aPts[aI + 1] - aPts[aI] );

    return std::acos( std::clamp( tin.Dot( tout ), -1.0, 1.0 ) );
}


/// +1 for a left turn at vertex aI of aPts, -1 for a right one.
double sideAt( const std::vector<VECTOR2D>& aPts, size_t aI )
{
    return cross( aPts[aI] - aPts[aI - 1], aPts[aI + 1] - aPts[aI] ) >= 0.0 ? 1.0 : -1.0;
}


/// Twice the area of the triangle vertex aI of aPts makes with its neighbours.
double areaAt( const std::vector<VECTOR2D>& aPts, size_t aI )
{
    return std::abs( cross( aPts[aI] - aPts[aI - 1], aPts[aI + 1] - aPts[aI] ) );
}


/// The tangent length a fillet of radius aR takes at a turn of aTheta; none fits a reversal.
double tangentOf( double aTheta, double aR )
{
    if( aTheta >= M_PI - 1e-6 )
        return std::numeric_limits<double>::infinity();

    return aR * std::tan( aTheta / 2.0 );
}


/**
 * Drop points within an IU of the one before (the end stays where it is: the point before it
 * goes instead) and vertices the spine runs straight through.
 */
void cleanSpine( std::vector<VECTOR2D>& aPts )
{
    if( aPts.size() < 2 )
        return;

    std::vector<VECTOR2D> out = { aPts.front() };

    for( size_t i = 1; i < aPts.size(); i++ )
    {
        if( ( aPts[i] - out.back() ).EuclideanNorm() >= 1.0 )
            out.push_back( aPts[i] );
        else if( i + 1 == aPts.size() && out.size() > 1 )
            out.back() = aPts[i];
    }

    for( size_t i = 1; i + 1 < out.size(); )
    {
        const VECTOR2D tin = unit( out[i] - out[i - 1] );
        const VECTOR2D tout = unit( out[i + 1] - out[i] );

        if( std::abs( cross( tin, tout ) ) < 1e-9 && tin.Dot( tout ) > 0.0 )
            out.erase( out.begin() + i );
        else
            i++;
    }

    aPts = std::move( out );
}


/// The point at arclength aS along aPts (aCum its arclengths), and the direction there.
VECTOR2D pointAlong( const std::vector<VECTOR2D>& aPts, const std::vector<double>& aCum, double aS,
                     VECTOR2D* aTangent = nullptr )
{
    const int      j = segmentAt( aCum, aS );
    const VECTOR2D t = unit( aPts[j + 1] - aPts[j] );

    if( aTangent )
        *aTangent = t;

    return aPts[j] + t * ( aS - aCum[j] );
}


/// The stretch of aPts from arclength aS0 to aS1.
std::vector<VECTOR2D> cutSpine( const std::vector<VECTOR2D>& aPts, double aS0, double aS1 )
{
    const std::vector<double> cum = arclengths( aPts );
    std::vector<VECTOR2D>     out = { pointAlong( aPts, cum, aS0 ) };

    for( size_t i = 1; i + 1 < aPts.size(); i++ )
    {
        if( cum[i] > aS0 + S_EPSILON && cum[i] < aS1 - S_EPSILON )
            out.push_back( aPts[i] );
    }

    out.push_back( pointAlong( aPts, cum, aS1 ) );
    return out;
}


/// Whether arclength aS lies on a chord of a rounded corner (aOnArc per segment of aCum).
bool onArc( const std::vector<double>& aCum, const std::vector<bool>& aOnArc, double aS )
{
    if( aCum.size() < 2 || aOnArc.empty() )
        return false;

    const int j = segmentAt( aCum, aS );

    return j >= 0 && j < (int) aOnArc.size() && aOnArc[j];
}


/**
 * aSeg cut to aBox (Liang-Barsky); false when none of it is inside.  A fan only meets the
 * copper near it, and a long lane cut to the fan's region is the same there however far away it
 * ends: what the fan is built from stays the same when the spine changes far off.
 */
bool clipTo( SEG& aSeg, const BOX2I& aBox )
{
    const VECTOR2D a( aSeg.A );
    const VECTOR2D d = VECTOR2D( aSeg.B ) - a;
    double         t0 = 0.0;
    double         t1 = 1.0;

    const double p[4] = { -d.x, d.x, -d.y, d.y };
    const double q[4] = { a.x - aBox.GetLeft(), aBox.GetRight() - a.x, a.y - aBox.GetTop(),
                          aBox.GetBottom() - a.y };

    for( int k = 0; k < 4; k++ )
    {
        if( p[k] == 0.0 )
        {
            if( q[k] < 0.0 )
                return false;

            continue;
        }

        const double r = q[k] / p[k];

        if( p[k] < 0.0 )
            t0 = std::max( t0, r );
        else
            t1 = std::min( t1, r );

        if( t0 > t1 )
            return false;
    }

    const SEG clipped( toGrid( a + d * t0 ), toGrid( a + d * t1 ) );
    aSeg = clipped;
    return true;
}


/// A running hash of ints, for the fans' inputs.
struct HASHER
{
    size_t m_h = 1469598103934665603ULL;

    void Add( long long aV )
    {
        m_h = ( m_h ^ (size_t) aV ) * 1099511628211ULL;
    }

    void Add( const VECTOR2I& aP )
    {
        Add( aP.x );
        Add( aP.y );
    }
};


/**
 * Fit the control points aPts (start and end fixed) to the bundle's curvature: afterwards the
 * fillet of radius aR at every corner fits on its two segments, each segment shared with the
 * neighbouring corner's fillet.  Where it does not, the worst segment first:
 *
 *   a corner next to an end slides along its far segment, away from the end;
 *   two turns the same way merge into one corner where their outer segments meet;
 *   an S-bend's two corners slide apart along their outer segments;
 *   else (a reversal, a hairpin, no room to slide) the vertex that moves the spine least goes.
 *
 * Every step is local: it moves a vertex and its neighbours only.  Returns how many vertices
 * went, adding where they were to aCuts.
 */
int fitSpine( std::vector<VECTOR2D>& aPts, double aR, std::vector<VECTOR2D>* aCuts )
{
    int cuts = 0;

    auto cut =
            [&]( size_t aI )
            {
                if( aCuts )
                    aCuts->push_back( aPts[aI] );

                aPts.erase( aPts.begin() + aI );
                cuts++;
            };

    auto need =
            [&]( const std::vector<VECTOR2D>& aP, size_t aI )
            {
                if( aI == 0 || aI + 1 >= aP.size() )
                    return 0.0;

                return tangentOf( turnAt( aP, aI ), aR );
            };

    auto fits =
            [&]( const std::vector<VECTOR2D>& aP, size_t aJ )
            {
                return need( aP, aJ ) + need( aP, aJ + 1 )
                       <= ( aP[aJ + 1] - aP[aJ] ).EuclideanNorm() + FIT_SLACK;
            };

    // The smallest aMove( pts, u ), u in (0, aMax], after which segments aJ0 to aJ1 all fit
    auto slide =
            [&]( const std::function<void( std::vector<VECTOR2D>&, double )>& aMove, double aMax,
                 size_t aJ0, size_t aJ1 )
            {
                if( !( aMax > 0.0 ) )
                    return false;

                std::vector<VECTOR2D> trial;

                auto ok =
                        [&]( double aU )
                        {
                            trial = aPts;
                            aMove( trial, aU );

                            for( size_t j = aJ0; j <= aJ1; j++ )
                            {
                                if( !fits( trial, j ) )
                                    return false;
                            }

                            return true;
                        };

                const int steps = 32;
                double    lo = 0.0;

                for( int k = 1; k <= steps; k++ )
                {
                    const double u = aMax * k / steps;

                    if( !ok( u ) )
                    {
                        lo = u;
                        continue;
                    }

                    // To a fixed precision, not one relative to aMax: where the slide stops
                    // must not depend on how much room there was beyond it
                    double hi = u;

                    for( int b = 0; b < 80 && hi - lo > 1e-6; b++ )
                    {
                        const double mid = ( lo + hi ) / 2.0;

                        if( ok( mid ) )
                            hi = mid;
                        else
                            lo = mid;
                    }

                    ok( hi );
                    aPts = std::move( trial );
                    return true;
                }

                return false;
            };

    const int limit = 8 * (int) aPts.size() + 16;

    for( int iter = 0; iter < limit; iter++ )
    {
        cleanSpine( aPts );

        const size_t n = aPts.size();

        if( n < 3 )
            return cuts;

        // A reversal takes no fillet at all
        size_t reversal = 0;

        for( size_t i = 1; i + 1 < n && !reversal; i++ )
        {
            if( turnAt( aPts, i ) >= M_PI - 1e-6 )
                reversal = i;
        }

        if( reversal )
        {
            cut( reversal );
            continue;
        }

        // The segment shortest of what its two corners need; the first on a tie
        size_t worst = n;
        double deficit = FIT_SLACK;

        for( size_t j = 0; j + 1 < n; j++ )
        {
            const double d = need( aPts, j ) + need( aPts, j + 1 )
                             - ( aPts[j + 1] - aPts[j] ).EuclideanNorm();

            if( d > deficit )
            {
                deficit = d;
                worst = j;
            }
        }

        if( worst == n )
            return cuts;

        const size_t a = worst;
        const size_t b = worst + 1;

        if( a == 0 )
        {
            // The first corner slides along its outgoing segment; the start stays put
            const VECTOR2D d = unit( aPts[2] - aPts[1] );
            const double   room = ( aPts[2] - aPts[1] ).EuclideanNorm() - need( aPts, 2 );

            if( !slide( [&]( std::vector<VECTOR2D>& aP, double aU ) { aP[1] += d * aU; }, room,
                        0, 1 ) )
            {
                cut( 1 );
            }

            continue;
        }

        if( b == n - 1 )
        {
            // The last corner slides back along its incoming segment; the end stays put
            const VECTOR2D d = unit( aPts[n - 2] - aPts[n - 3] );
            const double   room = ( aPts[n - 2] - aPts[n - 3] ).EuclideanNorm() - need( aPts, n - 3 );

            if( !slide( [&]( std::vector<VECTOR2D>& aP, double aU ) { aP[n - 2] -= d * aU; }, room,
                        n - 3, n - 2 ) )
            {
                cut( n - 2 );
            }

            continue;
        }

        const VECTOR2D d1 = unit( aPts[a] - aPts[a - 1] );
        const VECTOR2D d2 = unit( aPts[b + 1] - aPts[b] );

        if( sideAt( aPts, a ) == sideAt( aPts, b ) )
        {
            // Two turns the same way: one corner, where the outer segments meet
            const double denom = cross( d1, d2 );

            if( turnAt( aPts, a ) + turnAt( aPts, b ) < M_PI - 1e-3 && std::abs( denom ) > 1e-9 )
            {
                const VECTOR2D w = aPts[b] - aPts[a];
                const double   lambda = cross( w, d2 ) / denom;
                const double   mu = cross( w, d1 ) / denom;

                if( lambda >= -FIT_SLACK && mu <= FIT_SLACK )
                {
                    aPts[a] = aPts[a] + d1 * lambda;
                    aPts.erase( aPts.begin() + b );
                    continue;
                }
            }
        }
        else
        {
            // An S-bend: its corners slide apart along the outer segments, the middle one
            // getting longer and shallower
            const double room = std::min( ( aPts[a] - aPts[a - 1] ).EuclideanNorm()
                                                  - need( aPts, a - 1 ),
                                          ( aPts[b + 1] - aPts[b] ).EuclideanNorm()
                                                  - need( aPts, b + 1 ) );

            if( slide( [&]( std::vector<VECTOR2D>& aP, double aU )
                       {
                           aP[a] -= d1 * aU;
                           aP[b] += d2 * aU;
                       },
                       room, a - 1, b ) )
            {
                continue;
            }
        }

        cut( areaAt( aPts, a ) <= areaAt( aPts, b ) ? a : b );
    }

    // It did not settle: straight from start to end
    for( size_t i = 1; i + 1 < aPts.size(); i++ )
    {
        if( aCuts )
            aCuts->push_back( aPts[i] );

        cuts++;
    }

    aPts = { aPts.front(), aPts.back() };
    return cuts;
}

} // namespace


void BRAID_BUNDLE::setPitch( int aPitch )
{
    m_pitch = aPitch;

    // The innermost lane keeps a pitch of radius, so no offset folds
    m_radius = std::max( HalfWidth() + m_pitch, (double) m_params.m_minCornerRadius );
}


double BRAID_BUNDLE::DetourReach() const
{
    // Detours are found for the bundle where no via is near
    const double width = TightWidth();

    // The largest shift at the steepest base ramp, its lead, the corners at both ends of the
    // ramp, the margin the detour is checked over, and the joining distance
    return MAX_DEFLECT_WIDTHS * width / std::tan( MAX_RAMP_ANGLE ) + m_tight + 4.0 * m_radius
           + JOIN_DETOUR_WIDTHS * width;
}


void BRAID_BUNDLE::build( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                          const std::vector<VECTOR2I>& aSpine )
{
    buildAt( aStart, aEnd, aSpine );

    // A fan that left nets out at the track pitch, or an end too close to its pads for one, may
    // come clean with the lanes spread at that end: a hop's via out of a lane needs a via's
    // room beside it, and spread lanes need no staircase to fan out at 45 degrees.  Each end is
    // judged on its own fan (what the other end does must not decide it): built again with the
    // ends that did better spread, kept when it fits no worse.
    if( !m_uniform && m_valid && m_settled && m_pitch != m_tight && m_params.m_spreadEndsForFans )
    {
        auto trouble =
                []( const BRAID_BUNDLE& aBundle, int aEnd )
                {
                    int count = aBundle.m_cramped[aEnd] ? 1 : 0;

                    // A peel left out along the way is not the end fan's trouble
                    for( const FAN_GAP& gap : aBundle.m_fanGaps )
                        count += !gap.m_peel && ( gap.m_atEnd ? 1 : 0 ) == aEnd;

                    return count;
                };

        // The bundle built again does not try again itself
        const bool fallback = m_params.m_fanRoomFallback;
        PARAMS     params = m_params;
        params.m_spreadEndsForFans = false;
        params.m_fanRoomFallback = false;

        for( int end = 0; end < 2; end++ )
            params.m_spreadEnds[end] = params.m_spreadEnds[end] || trouble( *this, end ) > 0;

        for( int tries = 0; tries < 2 && params.m_spreadEnds != m_params.m_spreadEnds; tries++ )
        {
            PHASE_TIMER  timer( PH_SPREAD_ENDS );
            BRAID_BUNDLE spread( aStart, aEnd, aSpine, params );
            const int    probes = m_probes;
            bool         better = spread.IsValid() && !spread.UniformPitch()
                                  && ( spread.Fits() || !m_fits );

            // The ends asked to spread that did not do better stay tight
            PARAMS kept = params;

            for( int end = 0; end < 2; end++ )
            {
                if( params.m_spreadEnds[end] && !m_params.m_spreadEnds[end]
                    && !( better && trouble( spread, end ) < trouble( *this, end ) ) )
                {
                    kept.m_spreadEnds[end] = m_params.m_spreadEnds[end];
                }
            }

            // Whichever is kept, the next bundle may find the other's fans
            auto keepFans =
                    []( BRAID_BUNDLE& aTo, BRAID_BUNDLE& aFrom )
                    {
                        for( int end = 0; end < 2; end++ )
                        {
                            aTo.m_altFanExact[end] = aFrom.m_fanExact[end];
                            aTo.m_altFanPieces[end] = std::move( aFrom.m_fanPieces[end] );
                            aTo.m_altFanHow[end] = std::move( aFrom.m_fanHow[end] );
                            aTo.m_altViaFanRows[end] = aFrom.m_viaFanRows[end];
                        }
                    };

            if( better && kept.m_spreadEnds == params.m_spreadEnds )
            {
                keepFans( spread, *this );
                *this = std::move( spread );
                m_params.m_spreadEndsForFans = true;
                m_params.m_fanRoomFallback = fallback;
                m_probes += probes;
                break;
            }

            m_probes += spread.ProbeCount();
            keepFans( *this, spread );
            params = kept;
        }
    }

    // (trial 2, finding 3) The room cut back for the fans (a 45 degree fan's depth, the via
    // fan's rows) can take the body so far from pads beside the spine that no fan reaches them:
    // where that end leaves nets out, the bundle without that room is built too, and the one
    // leaving fewer ends out kept (as the via fan falls back when its vias find no room)
    if( !m_uniform && m_valid && !m_params.m_problemsOnly && m_params.m_fanRoomFallback )
    {
        auto leftOut =
                []( const BRAID_BUNDLE& aBundle, int aEnd )
                {
                    int count = 0;

                    // A peel left out along the way is not the end fan's room's doing
                    for( const FAN_GAP& gap : aBundle.m_fanGaps )
                        count += !gap.m_peel && ( gap.m_atEnd ? 1 : 0 ) == aEnd;

                    return count;
                };

        PARAMS params = m_params;
        params.m_fanRoomFallback = false;

        for( int end = 0; end < 2; end++ )
        {
            if( m_roomTrim[end] && leftOut( *this, end ) > 0 )
                params.m_fanRoom[end] = false;
        }

        if( params.m_fanRoom != m_params.m_fanRoom )
        {
            PHASE_TIMER  timer( PH_FAN_ROOM );
            BRAID_BUNDLE bare( aStart, aEnd, aSpine, params );

            // Better: more nets connected at both ends, or as many with fewer ends left out
            auto connected =
                    []( const BRAID_BUNDLE& aBundle )
                    {
                        std::set<int> out;

                        for( const FAN_GAP& gap : aBundle.m_fanGaps )
                            out.insert( gap.m_net );

                        return (int) aBundle.m_runs.size() - (int) out.size();
                    };

            // ... and never with more of the body's own problems (the body run on into the
            // pads' copper, blocked or squeezed where it stopped short before)
            auto bodyProblems =
                    []( const BRAID_BUNDLE& aBundle )
                    {
                        return std::count_if( aBundle.m_problems.begin(), aBundle.m_problems.end(),
                                              []( const PROBLEM& aProblem )
                                              {
                                                  return aProblem.m_kind != PROBLEM_KIND::FAN_ROOM;
                                              } );
                    };

            const int  was = connected( *this );
            const int  now = bare.IsValid() ? connected( bare ) : -1;
            const bool better = now > was
                                || ( now == was && bare.m_fanGaps.size() < m_fanGaps.size() );

            if( bare.IsValid() && !bare.UniformPitch() && ( bare.Fits() || !m_fits ) && better
                && bodyProblems( bare ) <= bodyProblems( *this ) )
            {
                const int probes = m_probes;

                *this = std::move( bare );
                m_params.m_fanRoomFallback = true;
                m_probes += probes;
            }
            else
            {
                m_probes += bare.ProbeCount();
            }
        }
    }

    // (hero finding 9) An end fan leaving a net out where two of that end's pads stand one
    // behind the other: the order that puts the nearer one's net on the pads' side is built too,
    // and kept when it connects more and has no more of the body's own problems
    if( m_valid && m_alongPairs && !m_params.m_alongTies && !m_params.m_problemsOnly )
    {
        bool endGap = false;

        for( const FAN_GAP& gap : m_fanGaps )
            endGap |= !gap.m_peel;

        if( endGap )
        {
            PARAMS params = m_params;
            params.m_alongTies = true;

            BRAID_BUNDLE along( aStart, aEnd, aSpine, params );

            auto connected =
                    []( const BRAID_BUNDLE& aBundle )
                    {
                        std::set<int> out;

                        for( const FAN_GAP& gap : aBundle.m_fanGaps )
                            out.insert( gap.m_net );

                        return (int) aBundle.m_runs.size() - (int) out.size();
                    };

            auto bodyProblems =
                    []( const BRAID_BUNDLE& aBundle )
                    {
                        return std::count_if( aBundle.m_problems.begin(), aBundle.m_problems.end(),
                                              []( const PROBLEM& aProblem )
                                              {
                                                  return aProblem.m_kind != PROBLEM_KIND::FAN_ROOM;
                                              } );
                    };

            if( along.IsValid() && connected( along ) > connected( *this )
                && bodyProblems( along ) <= bodyProblems( *this ) )
            {
                const int probes = m_probes;

                *this = std::move( along );
                m_params.m_alongTies = false;
                m_probes += probes;
                return;
            }

            m_probes += along.ProbeCount();
        }
    }

    if( m_uniform || !m_valid || ( m_settled && ( m_fits || !m_params.m_uniformIfItFits ) ) )
        return;

    // The spreads did not settle (or, when asked, the bundle does not fit with them): the
    // bundle at one pitch, as it was before the pitch followed the vias, goes instead when that
    // has fewer problems (or fits).  A switch of the whole bundle, so not local: rare by design.
    // (Trial finding 7: one pitch can be twice as wide and fit no better.)  Where the spreads
    // did not settle is a problem of the bundle kept (spreadUnsettled()).
    PARAMS params = m_params;
    params.m_uniformPitch = true;

    // Judged on its problems, so built without runs or fans; in full only when taken (trial
    // finding 16: on a blocked bundle the one pitch alternative cost a third of every rebuild)
    params.m_problemsOnly = true;

    PHASE_TIMER  timer( PH_UNIFORM );
    BRAID_BUNDLE uniform( aStart, aEnd, aSpine, params );

    // Both were built: both count
    const int tightProbes = m_probes;
    int       uniformProbes = uniform.ProbeCount();

    // Counted without the fans' room (FAN_ROOM): the one pitch's fans are not built, its ends
    // are spread by being one pitch, and the via fan's room (pads off the front layer) cramps a
    // tight end where a spread one is not, which an unsettled bundle does not try
    // (m_spreadEndsForFans).  Where the spreads did not settle (UNSETTLED) does count.
    auto bodyProblems =
            []( const std::vector<PROBLEM>& aProblems )
            {
                return std::count_if( aProblems.begin(), aProblems.end(),
                                      []( const PROBLEM& aProblem )
                                      {
                                          return aProblem.m_kind != PROBLEM_KIND::FAN_ROOM;
                                      } );
            };

    const bool fewer = bodyProblems( uniform.Problems() ) < bodyProblems( m_problems );

    if( uniform.IsValid() && ( !m_settled ? fewer : ( uniform.Fits() && !m_fits ) ) )
    {
        params.m_problemsOnly = m_params.m_problemsOnly;
        uniform = BRAID_BUNDLE( aStart, aEnd, aSpine, params );
        uniformProbes += uniform.ProbeCount();

        *this = std::move( uniform );
        m_params.m_uniformPitch = false;
        m_probes += tightProbes;
    }
    else
    {
        m_probes += uniformProbes;
    }
}


void BRAID_BUNDLE::buildAt( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd,
                            const std::vector<VECTOR2I>& aSpine )
{
    PHASE_TIMER           timer( PH_BUILD_AT );
    std::vector<VECTOR2D> spine;

    for( const VECTOR2I& p : aSpine )
        spine.emplace_back( p );

    cleanSpine( spine );

    if( spine.size() < 2 || aStart.empty() )
        return;

    const int width = m_params.m_trackWidth;
    const int clearance = m_params.m_clearance;

    // Lanes are a via's pitch apart where vias stand (a stage's dive and surface, an
    // underpass's two rows), a track's pitch elsewhere; at one pitch, the via's whenever a via
    // may land anywhere (any stage, or the front layer blocked somewhere), when uniform.  The
    // corners are rounded for the via's pitch: a spread may stand on one.
    // The lane gap the user chose, never below the clearance; the vias' pitch never below it
    m_laneGap = std::max( m_params.m_laneGap, clearance );
    m_laneGapRaised = m_params.m_laneGap > 0 && m_params.m_laneGap < clearance;

    const int viaClearance = std::max( m_params.m_viaClearance, clearance );
    const int trackPitch = width + m_laneGap + PITCH_HEADROOM;
    const int viaPitch = std::max( m_params.m_viaDiameter + viaClearance, width + m_laneGap )
                         + PITCH_HEADROOM;

    // Lane orders: across the first direction of the spine as the bundle at its widest would
    // follow it at the start, the last one at the end
    m_lanes = (int) aStart.size();
    setPitch( viaPitch );

    std::vector<VECTOR2D> fitted = spine;
    fitSpine( fitted, m_radius, nullptr );

    // Pads across the spine: in groups of pads tied across (PARAMS::m_tieAcross), each pad's
    // distance from the body (aAway: -1 at the start, whose pads are behind it, +1 at the end)
    struct ACROSS_KEY
    {
        double m_across;
        double m_away;
        bool   m_back;
        int    m_net;
        int    m_group;
    };

    const double tieAcross = std::max( 0.0, m_params.m_tieAcross ) * trackPitch;

    auto keysAcross =
            [&]( const std::vector<PAD_END>& aPads, const VECTOR2D& aOrigin, const VECTOR2D& aT,
                 double aAway )
            {
                VECTOR2D                n = leftNormal( aT );
                std::vector<ACROSS_KEY> keys;

                for( const PAD_END& pad : aPads )
                {
                    VECTOR2D d = VECTOR2D( pad.m_pos ) - aOrigin;
                    keys.push_back( { d.Dot( n ), aAway * d.Dot( aT ), !pad.m_onFront, pad.m_net,
                                      0 } );
                }

                std::sort( keys.begin(), keys.end(),
                           []( const ACROSS_KEY& aA, const ACROSS_KEY& aB )
                           {
                               return std::tie( aA.m_across, aA.m_away, aA.m_back, aA.m_net )
                                      < std::tie( aB.m_across, aB.m_away, aB.m_back, aB.m_net );
                           } );

                // A group runs from its first pad to the last nearer than a tie to it
                for( size_t i = 1, first = 0; i < keys.size(); i++ )
                {
                    if( keys[i].m_across - keys[first].m_across >= tieAcross )
                        first = i;

                    keys[i].m_group = keys[i - 1].m_group + ( first == i ? 1 : 0 );
                }

                return keys;
            };

    // The order across: tied pads as their nets go in aOther (none crossing), else nearest the
    // body first, the front layer first, then by net: nothing the spine's direction decides
    auto orderOf =
            [&]( std::vector<ACROSS_KEY> aKeys, const std::vector<int>& aOther )
            {
                std::map<int, int> rank;

                for( int i = 0; i < (int) aOther.size(); i++ )
                    rank[aOther[i]] = i;

                // (trial 2, finding 3) Ties are pads side by side across the spine's way (a
                // two-row header end on, fingers' A and B sides): two at a place.  More in one
                // group is a row along the spine, which its fan sweeps: those keep their order
                // along it, whatever the other end's
                std::map<int, int> groupSize;
                std::map<int, int> groupOf;

                for( const ACROSS_KEY& key : aKeys )
                {
                    groupSize[key.m_group]++;
                    groupOf[key.m_net] = key.m_group;
                }

                // (hero finding 9) Two pads tied across but one behind the other along the
                // spine (two pads of a row the spine ends beside, H1.4 and H1.6) are not side by
                // side: the fan to the further one passes the nearer one, so the nearer one's net
                // takes the lane on the pads' side, whatever the other end's order.  Per such
                // group, the side the pads lie on (-1: lane 0's).
                std::map<int, double> alongSide;

                {
                    std::map<int, std::vector<const ACROSS_KEY*>> groups;

                    for( const ACROSS_KEY& key : aKeys )
                        groups[key.m_group].push_back( &key );

                    for( const auto& [g, keys] : groups )
                    {
                        if( keys.size() != 2 )
                            continue;

                        const double along = std::abs( keys[0]->m_away - keys[1]->m_away );
                        const double across = std::abs( keys[0]->m_across - keys[1]->m_across );
                        const double side = keys[0]->m_across + keys[1]->m_across;

                        if( along > std::max( across, 2.0 * tieAcross ) && std::abs( side ) > tieAcross )
                        {
                            m_alongPairs = true;

                            if( m_params.m_alongTies )
                                alongSide[g] = side < 0.0 ? -1.0 : 1.0;
                        }
                    }
                }

                auto rankOf =
                        [&]( int aNet )
                        {
                            auto it = rank.find( aNet );

                            if( it == rank.end() || groupSize[groupOf[aNet]] > 2
                                || alongSide.count( groupOf[aNet] ) )
                            {
                                return std::numeric_limits<int>::max();
                            }

                            return it->second;
                        };

                // Along such a pair the nearer first on lane 0's side, last on the other
                auto awayOf =
                        [&]( const ACROSS_KEY& aKey )
                        {
                            auto it = alongSide.find( aKey.m_group );
                            return it != alongSide.end() && it->second > 0.0 ? -aKey.m_away
                                                                              : aKey.m_away;
                        };

                std::stable_sort( aKeys.begin(), aKeys.end(),
                                  [&]( const ACROSS_KEY& aA, const ACROSS_KEY& aB )
                                  {
                                      return std::make_tuple( aA.m_group, rankOf( aA.m_net ),
                                                              awayOf( aA ), aA.m_back, aA.m_net )
                                             < std::make_tuple( aB.m_group, rankOf( aB.m_net ),
                                                                awayOf( aB ), aB.m_back, aB.m_net );
                                  } );

                std::vector<int> order;

                for( const ACROSS_KEY& key : aKeys )
                    order.push_back( key.m_net );

                return order;
            };

    std::vector<int> startOrder;
    std::vector<int> targetOrder;

    // Peel-offs: which nets leave by a side, worked out on the spine as drawn and kept for the
    // body (the body's own spine, cut back and rounded, schedules where).  With every net riding
    // to the end, nothing below changes.
    std::vector<int>      sideOrder[2];   // LEFT, RIGHT: by rank, first to leave first
    std::map<int, double> due;

    m_peelOn = false;
    m_sides.clear();

    if( m_params.m_peel.m_enabled && fitted.size() >= 2 )
    {
        // The start's order as the plan will have it, ties broken the same way
        const std::vector<int> start = orderOf(
                keysAcross( aStart, fitted.front(), unit( fitted[1] - fitted[0] ), -1.0 ),
                orderOf( keysAcross( aEnd, fitted.back(),
                                     unit( fitted.back() - fitted[fitted.size() - 2] ), 1.0 ),
                         {} ) );

        std::unique_ptr<BRAID_EXITS> drawn = exitsAlong( spine, aEnd, start, nullptr );

        // (trial 2, finding 3) Side exits near the spine's end that crowd each other (no peel
        // length between them before the end) would all leave from one spot: their pads lie at
        // the end, so they ride to it and the end fan takes them, every end zone exit of that
        // side together
        if( drawn && drawn->IsValid() )
        {
            std::map<int, BRAID_EXITS::SIDE> toEnd;
            const double endZone = drawn->Length() - drawn->Params().m_endZone;


            for( const BRAID_EXITS::PROBLEM& p : drawn->Problems() )
            {
                const BRAID_EXITS::EXIT* crowded = drawn->PreferredExit( p.m_net );

                if( p.m_kind != BRAID_EXITS::PROBLEM_KIND::CROWDED || !crowded
                    || crowded->m_side == BRAID_EXITS::SIDE::END )
                {
                    continue;
                }

                // The end's share of the spine: the end zone, or as long as that side's exits
                // would need a peel length each
                int sameSide = 0;

                for( const BRAID_EXITS::EXIT& e : drawn->Preferred() )
                    sameSide += e.m_side == crowded->m_side ? 1 : 0;

                const double zone = std::min( endZone, drawn->Length()
                                                             - sameSide * drawn->Params().m_peelLength );

                if( crowded->m_close < zone )
                    continue;

                for( const BRAID_EXITS::EXIT& e : drawn->Preferred() )
                {
                    if( e.m_side == crowded->m_side && e.m_close >= zone
                        && !m_params.m_peel.m_nudges.count( e.m_net ) )
                    {
                        toEnd[e.m_net] = BRAID_EXITS::SIDE::END;
                    }
                }
            }

            if( !toEnd.empty() )
            {
                std::unique_ptr<BRAID_EXITS> again = exitsAlong( spine, aEnd, start, &toEnd );

                if( again && again->IsValid() )
                    drawn = std::move( again );
            }
        }

        if( drawn && drawn->IsValid() )
        {
            for( const BRAID_EXITS::EXIT& e : drawn->Preferred() )
            {
                m_sides[e.m_net] = e.m_side;
                m_peelOn |= e.m_side != BRAID_EXITS::SIDE::END;
            }

            sideOrder[0] = drawn->SideOrder( BRAID_EXITS::SIDE::LEFT );
            sideOrder[1] = drawn->SideOrder( BRAID_EXITS::SIDE::RIGHT );
            due = drawn->Due();
        }

        if( !m_peelOn )
            m_sides.clear();
    }

    m_sidePads.clear();

    for( const PAD_END& pad : aEnd )
    {
        auto it = m_sides.find( pad.m_net );

        if( it != m_sides.end() && it->second != BRAID_EXITS::SIDE::END )
            m_sidePads.push_back( pad );
    }

    auto isEnd =
            [&]( int aNet )
            {
                auto it = m_sides.find( aNet );
                return it == m_sides.end() || it->second == BRAID_EXITS::SIDE::END;
            };

    auto makePlan =
            [&]()
            {
                PHASE_TIMER timer( PH_PLAN );
                const std::vector<ACROSS_KEY> startKeys =
                        keysAcross( aStart, fitted.front(), unit( fitted[1] - fitted[0] ), -1.0 );
                const std::vector<ACROSS_KEY> endKeys =
                        keysAcross( aEnd, fitted.back(),
                                    unit( fitted.back() - fitted[fitted.size() - 2] ), 1.0 );

                // The end's ties by geometry alone; the start's after the end, the end's after
                // the start: ties at one end follow the other, ties at both agree
                startOrder = orderOf( startKeys, orderOf( endKeys, {} ) );
                targetOrder = orderOf( endKeys, startOrder );

                if( !m_peelOn )
                {
                    // Due is uniform: stages go in group order
                    m_plan = std::make_unique<BRAID_PLAN>( startOrder, targetOrder,
                                                           std::map<int, double>(),
                                                           m_params.m_groups, m_params.m_pairs );
                }
                else
                {
                    // The order the bundle must reach: lane 0's edge leavers outermost first,
                    // the nets riding to the end in their pads' order across it, then the far
                    // edge's leavers, outermost last.  Stages go by who leaves soonest.
                    std::vector<int> target = sideOrder[0];

                    for( int net : targetOrder )
                    {
                        if( isEnd( net ) )
                            target.push_back( net );
                    }

                    target.insert( target.end(), sideOrder[1].rbegin(), sideOrder[1].rend() );
                    targetOrder = std::move( target );

                    m_plan = std::make_unique<BRAID_PLAN>( startOrder, targetOrder, due,
                                                           m_params.m_groups, m_params.m_pairs );
                }

                if( !m_plan->IsValid() )
                    m_plan.reset();

                return m_plan != nullptr;
            };

    if( !makePlan() )
        return;

    // Milestone 8: the body stops short of the pads, with room for the fans.  The spine is cut
    // back at each end as far as that end's pads need; only the spine near an end decides it.
    {
        // The ends are at the track pitch unless uniform; the corner there is rounded for
        // the bundle at its widest
        const int             widest = m_plan->StageCount() > 0 ? viaPitch : trackPitch;
        auto fanPitch =
                [&]( int aEnd )
                {
                    return ( m_uniform || m_params.m_spreadEnds[aEnd] ) ? widest : trackPitch;
                };

        PHASE_TIMER           timer( PH_TRIM );
        const double          radius = ( m_lanes - 1 ) / 2.0 * widest + widest;
        std::vector<VECTOR2D> reversed( spine.rbegin(), spine.rend() );
        std::vector<int>      endAcross( targetOrder.rbegin(), targetOrder.rend() );
        const double          total = arclengths( spine ).back();

        double clear[2] = { -1.0, -1.0 };

        m_trim[0] = trimFor( spine, aStart, startOrder, fanPitch( 0 ), radius, m_cramped[0], 0.0,
                             m_params.m_fanRoom[0], &clear[0] );

        if( !m_peelOn )
        {
            m_trim[1] = trimFor( reversed, aEnd, endAcross, fanPitch( 1 ), radius, m_cramped[1],
                                 0.0, m_params.m_fanRoom[1], &clear[1] );
        }
        else
        {
            // Only the nets riding to the end fan out there, where they stand in the narrowed
            // body: the lanes of the nets gone by lane 0's edge are empty on that side
            std::vector<PAD_END> endPads;
            std::vector<int>     endNets;

            for( const PAD_END& pad : aEnd )
            {
                if( isEnd( pad.m_net ) )
                    endPads.push_back( pad );
            }

            for( int net : endAcross )
            {
                if( isEnd( net ) )
                    endNets.push_back( net );
            }

            const double gone = ( (double) sideOrder[0].size() - (double) sideOrder[1].size() )
                                / 2.0;

            m_cramped[1] = false;
            m_trim[1] = endPads.empty() ? 0.0
                                        : trimFor( reversed, endPads, endNets, fanPitch( 1 ),
                                                   radius, m_cramped[1], -gone * fanPitch( 1 ),
                                                   m_params.m_fanRoom[1], &clear[1] );
        }

        // Where the fans' room took the body further back than clear of the pads
        for( int end = 0; end < 2; end++ )
            m_roomTrim[end] = clear[end] >= 0.0 && m_trim[end] > clear[end] + S_EPSILON;

        // Never more than most of the spine between them
        const double most = 0.7 * total;

        if( m_trim[0] + m_trim[1] > most )
        {
            const double scale = most / ( m_trim[0] + m_trim[1] );

            m_trim[0] *= scale;
            m_trim[1] *= scale;
            m_cramped[0] = m_cramped[1] = true;
        }

        if( m_trim[0] > S_EPSILON || m_trim[1] > S_EPSILON )
        {
            spine = cutSpine( spine, m_trim[0], total - m_trim[1] );
            cleanSpine( spine );

            if( spine.size() < 2 )
                return;

            m_lanes = (int) aStart.size();
            setPitch( viaPitch );
            fitted = spine;
            fitSpine( fitted, m_radius, nullptr );

            if( !makePlan() )
                return;
        }
    }

    m_lanes = (int) startOrder.size();

    // Keeps the motion in a stage window clear of the window's vias
    m_lead = m_params.m_viaDiameter / 2.0 + width / 2.0 + viaClearance + PITCH_HEADROOM
             + std::max( 0, m_params.m_crossingLead );
    m_step = std::max( 1.0, width / 2.0 );

    // A spread holds the via pitch this far past its vias: along a straight, no copper of
    // another net nearer than that comes nearer than a via's clearance
    m_viaReach = m_lead + ( m_params.m_spreadMargin < 0 ? m_step : m_params.m_spreadMargin );

    // The spine at a pitch: fitted to the bundle's curvature, loops cut, the obstacles passed
    // one by one, then probed in full
    std::vector<VECTOR2D> cuts;
    std::vector<VECTOR2D> loops;
    std::vector<VECTOR2D> k;

    auto shape =
            [&]( int aPitch )
            {
                PHASE_TIMER timer( PH_SHAPE );
                setPitch( aPitch );
                m_tight = m_uniform ? aPitch : trackPitch;
                m_ramp = rampLength( m_tight, m_pitch, width + clearance, m_lanes,
                                     m_params.m_rampSlope, m_params.m_fan.m_chordError );
                m_spreads.clear();
                m_spreadBlocked.clear();
                cuts.clear();
                loops.clear();
                k = spine;

                fitSpine( k, m_radius, &cuts );
                cutLoops( k, cuts, loops );
                geometry( k );

                if( detourAll( k ) )
                {
                    cutLoops( k, cuts, loops );
                    geometry( k );
                }

                flagCuts( cuts, loops );
            };

    // (A layer change is a row of vias too)
    shape( m_plan->StageCount() > 0 || m_params.m_layerChange ? viaPitch : trackPitch );

    if( m_pitch != viaPitch && !m_blockedFront.empty() )
        shape( viaPitch );

    m_settled = settle( k, cuts, loops );

    // Peel-offs: the exits scheduled with the stages as laid out; the stages and probes again
    // until they agree
    m_exits.clear();
    m_exitProblems.clear();
    m_probeGone.clear();
    m_pushes.clear();
    m_stagesFirstFit = false;

    if( m_peelOn )
        schedulePeels( aEnd, k, cuts, loops );

    // The stages need more spine than there is: the body runs on straight past its end, as
    // far as they need
    const double before = m_length;

    for( int tries = 0; m_overrun > 0.0 && tries < 4 && !m_sp.m_tangent.empty(); tries++ )
    {
        k.push_back( k.back() + m_sp.m_tangent.back() * m_overrun );
        cleanSpine( k );
        geometry( k );
        flagCuts( cuts, loops );
        m_settled = settle( k, cuts, loops );
        addProblem( PROBLEM_KIND::OVERRUN, before, m_length );
    }

    if( !m_settled && !m_uniform )
        spreadUnsettled( k, cuts, loops );

    m_deflectedSpine.clear();

    for( const VECTOR2D& p : k )
        m_deflectedSpine.push_back( toGrid( p ) );

    // Milestone 8: an end too close to its pads for the fan to come clean, and too short to be
    // cut back far enough
    if( m_cramped[0] )
        addProblem( PROBLEM_KIND::FAN_ROOM, 0.0, std::min( m_length, m_runway ) );

    if( m_cramped[1] )
        addProblem( PROBLEM_KIND::FAN_ROOM, std::max( 0.0, m_length - m_runway ), m_length );

    if( m_params.m_problemsOnly )
    {
        m_valid = true;
        return;
    }

    // The runs, then the fans; a net staying down to its end pad whose fan does not come clean
    // on the other layer surfaces where it did before, and its fan is made again
    std::set<int> stayDown = stayDownNets( aEnd );

    buildRuns( aStart, aEnd, stayDown );

    std::set<int> surface = buildFans( aStart, aEnd, stayDown );

    // (After a layer change there is no surfacing: the nets are down to the end)
    if( !surface.empty() && !LayerChanged() )
    {
        for( int net : surface )
            stayDown.erase( net );

        buildRuns( aStart, aEnd, stayDown );
        buildFans( aStart, aEnd, stayDown );
    }

    // An end cut back short of the room its fan was thought to need whose fan came clean all
    // the same (a spine bent right by the pads, say) has no problem to report: the room was a
    // guess, the fan is the answer
    for( int end = 0; end < 2; end++ )
    {
        if( !m_cramped[end] )
            continue;

        bool gap = false;

        for( const FAN_GAP& g : m_fanGaps )
            gap |= !g.m_peel && ( g.m_atEnd ? 1 : 0 ) == end;

        if( gap )
            continue;

        std::erase_if( m_problems,
                       [&]( const PROBLEM& aProblem )
                       {
                           return aProblem.m_kind == PROBLEM_KIND::FAN_ROOM
                                  && ( end == 0 ? aProblem.m_s0 <= S_EPSILON
                                                : aProblem.m_s1 >= m_length - S_EPSILON );
                       } );

        m_fits = m_problems.empty();
    }

    // The nets leaving along the way, each to its pad, clear of all the above
    if( m_peelOn )
        buildPeels( aStart, aEnd );

    m_valid = true;
}


double BRAID_BUNDLE::fanReach() const
{
    // A few bundle widths and twenty track spacings: the pads trimFor() looks at
    return 4.0 * Width() + 20.0 * ( m_params.m_trackWidth + m_params.m_clearance );
}


double BRAID_BUNDLE::trimFor( const std::vector<VECTOR2D>& aSpine, const std::vector<PAD_END>& aPads,
                              const std::vector<int>& aOrder, int aPitch, double aRadius,
                              bool& aCramped, double aShift, bool aRoom, double* aClear ) const
{
    aCramped = false;

    if( aClear )
        *aClear = -1.0;

    if( aSpine.size() < 2 || aPads.empty() || aOrder.empty() )
        return 0.0;

    const std::vector<double> cum = arclengths( aSpine );
    const double              length = cum.back();
    const int                 lanes = (int) aOrder.size();
    const double              half = ( lanes - 1 ) / 2.0 * aPitch + std::abs( aShift );
    const double              width = 2.0 * half + aPitch;
    const double              track = m_params.m_trackWidth;
    const double              gap = track + m_params.m_clearance;
    const double              escape = track / 2.0 + m_params.m_clearance;

    // The body's copper keeps a clearance and a fan track's room from the pads
    const double keep = half + gap / 2.0 + m_params.m_clearance + gap;

    // The via fan's depth: the lanes' stubs, two rows of vias a via pitch apart with their
    // clearances either side, and a curve's run into the first
    // ... and the curves spreading the lanes to the zig-zag's half channel (a via, a track and
    // their clearances), at the fans' least radius
    const double viaR = m_params.m_viaDiameter / 2.0;
    const double halfChannel = viaR + track / 2.0 + m_params.m_clearance;
    const double spreadBy = std::max( 0.0, lanes / 2.0 * ( halfChannel - aPitch ) );
    const double viaRoom = gap + 2.0 * ( viaR + m_params.m_clearance ) + track / 2.0
                           + ( m_params.m_viaDiameter + m_params.m_clearance ) + 2.0 * gap
                           + std::sqrt( 6.0 * spreadBy * BRAID_FAN::MinRadius( m_params ) );

    // Pads further off than this are a long way to go, not a fan: they do not move the body
    const double reach = 4.0 * width + 20.0 * gap;

    // The room for the fan comes from wherever along the spine it is: the cut may pass the
    // user's last vertices, the body then ending before those bends and the fan following them
    // to the pads.  Never inside a corner's rounding, though: a cut that leaves a corner less
    // than its fillet's tangent length before it would make the body's end cut that corner.
    // So the cut lands on a straight with the whole fillet still ahead of it, or right on a
    // vertex (its corner gone with the stretch cut off).  Only the spine within the fan's reach
    // of the end decides it.
    const double most = std::max( 0.0, std::min( reach, 0.35 * length ) );
    const double step = std::max( m_step, aPitch / 2.0 );

    std::vector<double> cuts;

    for( double t = 0.0; t <= most + S_EPSILON; t += step )
        cuts.push_back( t );

    for( size_t v = 1; v + 1 < aSpine.size() && cum[v] <= most + S_EPSILON; v++ )
        cuts.push_back( cum[v] );

    std::sort( cuts.begin(), cuts.end() );

    auto inCorner =
            [&]( double aT )
            {
                for( size_t v = 1; v + 1 < aSpine.size(); v++ )
                {
                    const double fillet = tangentOf( turnAt( aSpine, v ), aRadius );

                    if( aT > cum[v] - fillet + S_EPSILON && aT < cum[v] - S_EPSILON )
                        return true;
                }

                return false;
            };

    // Neighbouring diagonals closer than the spacing turn one after another: the staircase
    const double stair = lanes / 2.0 * std::max( 0.0, gap * M_SQRT2 - aPitch );

    std::map<int, int> laneOf;

    for( int k = 0; k < lanes; k++ )
        laneOf[aOrder[k]] = k;

    std::vector<const PAD_END*> near;

    for( const PAD_END& pad : aPads )
    {
        if( ( VECTOR2D( pad.m_pos ) - aSpine.front() ).EuclideanNorm() < reach && laneOf.count( pad.m_net ) )
            near.push_back( &pad );
    }

    if( near.empty() )
        return 0.0;

    double best = -1.0;
    double bestNeed = std::numeric_limits<double>::max();
    double firstClear = -1.0;

    // Curved fans: the delta's depth on the stretch it was worked out for
    const bool curved = m_params.m_fan.m_style == BRAID_FAN_PARAMS::STYLE::CURVED;
    int        deltaSegment = -1;
    double     deltaDepth = std::numeric_limits<double>::max();

    // (hero finding 2) How far the room may take the cut: from the first spot with every pad
    // ahead, as far as the fan there lacks and a bundle width more (on a straight the depth
    // grows as fast as the cut).  Not on until the fan has its room wherever that is: through
    // bends the depth grows slower than the cut, and a fan that took the whole S-bend near the
    // end as straight tracks is worse than a cramped one (which the bundle then reports, and
    // build() weighs against no room at all, PARAMS::m_fanRoomFallback)
    double aheadAt = -1.0;
    double bound = std::numeric_limits<double>::max();

    for( double t : cuts )
    {
        if( t > bound + S_EPSILON )
            break;

        if( inCorner( t ) )
            continue;

        VECTOR2D       tangent;
        const VECTOR2D at = pointAlong( aSpine, cum, t, &tangent );
        const VECTOR2D out = -tangent;
        const VECTOR2D across = leftNormal( tangent );

        // The body from here on, as far as it could meet these pads, keeps clear of them
        bool clearOf = true;

        for( size_t j = 0; j + 1 < aSpine.size() && clearOf; j++ )
        {
            const double a = std::max( t, cum[j] );
            const double b = std::min( std::min( length / 2.0, t + reach ), cum[j + 1] );

            if( b <= a )
                continue;

            const SEG seg( toGrid( pointAlong( aSpine, cum, a ) ), toGrid( pointAlong( aSpine, cum, b ) ) );

            for( const PAD_END* pad : near )
            {
                if( BRAID_FAN::PadDistance( *pad, seg ) < keep )
                {
                    clearOf = false;
                    break;
                }
            }
        }

        if( !clearOf )
            continue;

        if( firstClear < 0.0 )
        {
            firstClear = t;

            if( aClear )
                *aClear = t;

            // No room asked for: the body only keeps clear of the pads
            if( !aRoom )
                return t;
        }

        // Pads not ahead are only waited for along the stretch the body is first clear on:
        // past a corner the spine is the user's way, not the fan's room.  A short first leg,
        // though (a bend drawn right by the pads), is the fan's to take: the body then starts
        // past that bend, and the fan curves in to the pads as it would to any end.
        if( best < 0.0 && segmentAt( cum, t ) != segmentAt( cum, firstClear )
            && cum[segmentAt( cum, t )] > ( lanes + 10.0 ) * gap )
        {
            break;
        }

        // Every pad ahead of the end, and room for a 45 degree fan: each net's diagonal ends
        // before its pad's exit
        bool   ahead = true;
        double need = -std::numeric_limits<double>::max();

        for( const PAD_END* pad : near )
        {
            const VECTOR2D rel = VECTOR2D( pad->m_pos ) - at;
            const double   depth = rel.Dot( out );
            const double   extent = BRAID_FAN::PadExtent( *pad, out );

            if( depth - extent <= 0.0 )
                ahead = false;

            const double offset = ( laneOf[pad->m_net] - ( lanes - 1 ) / 2.0 ) * aPitch + aShift;

            need = std::max( need, std::abs( rel.Dot( across ) - offset ) + escape + extent + gap
                                           + stair - depth );

            // A pad off the front layer is reached through a via: room for the via fan's two
            // staggered rows, clear of the lanes' ends and of the pads (BRAID_FAN::PlanVias())
            if( !pad->m_onFront && m_params.m_fan.m_viaFan )
                need = std::max( need, std::abs( rel.Dot( across ) - offset ) + extent + viaRoom
                                               - depth );
        }

        // Curved: room for the delta (BRAID_FAN::DeltaDepth(), the same all along a straight)
        // does too, when it comes first; never cut back further than for the staircase (where
        // the delta has no room, the nets take curves of their own)
        bool deltaFits = false;

        if( curved && ahead )
        {
            if( segmentAt( cum, t ) != deltaSegment )
            {
                deltaSegment = segmentAt( cum, t );

                std::vector<std::pair<double, double>> lanePad;

                for( const PAD_END* pad : near )
                {
                    lanePad.emplace_back( ( laneOf[pad->m_net] - ( lanes - 1 ) / 2.0 ) * aPitch + aShift,
                                          ( VECTOR2D( pad->m_pos ) - at ).Dot( across ) );
                }

                std::sort( lanePad.begin(), lanePad.end() );

                std::vector<double> laneAt;
                std::vector<double> padAt;

                for( const auto& [l, p] : lanePad )
                {
                    laneAt.push_back( l );
                    padAt.push_back( p );
                }

                deltaDepth = BRAID_FAN::DeltaDepth( m_params, laneAt, padAt );
            }

            double nearest = std::numeric_limits<double>::max();

            for( const PAD_END* pad : near )
            {
                nearest = std::min( nearest, ( VECTOR2D( pad->m_pos ) - at ).Dot( out )
                                                     - BRAID_FAN::PadExtent( *pad, out ) - escape
                                                     - std::max( 0, m_params.m_fan.m_padRun ) );
            }

            deltaFits = deltaDepth <= nearest;

            // ... but the delta is for pads on the front layer; one through a via needs its room
            for( const PAD_END* pad : near )
            {
                if( !pad->m_onFront && m_params.m_fan.m_viaFan )
                    deltaFits = false;
            }
        }

        if( ahead && ( need <= 0.0 || deltaFits ) )
            return t;

        if( ahead && aheadAt < 0.0 )
        {
            aheadAt = t;

            double lacks = std::max( 0.0, need );

            // (the delta's depth, when the delta could do: pads on the front layer only)
            bool viaPads = false;

            for( const PAD_END* pad : near )
                viaPads |= !pad->m_onFront && m_params.m_fan.m_viaFan;

            if( curved && !viaPads && deltaDepth < std::numeric_limits<double>::max() )
                lacks = std::min( lacks, std::max( 0.0, deltaDepth ) );

            bound = t + lacks + width;
        }

        if( ahead && need < bestNeed )
        {
            bestNeed = need;
            best = t;
        }
    }

    // Pads that never all come ahead (beside the spine, behind it): the body only keeps clear
    // of them, and the fan takes them as it can
    if( best < 0.0 && firstClear >= 0.0 )
        return firstClear;

    aCramped = true;

    if( best >= 0.0 )
        return best;

    // As far as it may go, short of a corner's rounding
    double cut = most;

    for( size_t v = aSpine.size() - 1; v-- > 1; )
    {
        const double fillet = tangentOf( turnAt( aSpine, v ), aRadius );

        if( cut > cum[v] - fillet + S_EPSILON && cut < cum[v] - S_EPSILON )
            cut = std::max( 0.0, cum[v] - fillet );
    }

    return cut;
}


std::set<int> BRAID_BUNDLE::stayDownNets( const std::vector<PAD_END>& aEnd ) const
{
    std::set<int> nets;

    // After a layer change every net arrives at its end pads on the other layer
    if( LayerChanged() )
    {
        for( const RUN& run : m_runs )
        {
            if( !ExitOf( run.m_net ) )
                nets.insert( run.m_net );
        }

        for( int net : m_plan->StartOrder() )
        {
            if( !ExitOf( net ) )
                nets.insert( net );
        }

        return nets;
    }

    if( m_windows.empty() )
        return nets;

    // A net of the last stage stays on the other layer to its end pad when the pad is there and
    // the other layer is open from the stage on: no lane moves after the last stage
    const WINDOW& last = m_windows.back();

    if( overlaps( m_blockedBack, last.m_s1, m_length ) )
        return nets;

    for( int net : m_plan->StageNets( last.m_stage ) )
    {
        // A net leaving along the way has no end pad down there
        if( ExitOf( net ) )
            continue;

        for( const PAD_END& pad : aEnd )
        {
            if( pad.m_net == net && pad.m_onBack )
                nets.insert( net );
        }
    }

    return nets;
}


std::vector<std::pair<SEG, int>> BRAID_BUNDLE::trackCopper( const RUN& aRun, const PIECE& aPiece,
                                                            size_t aBody,
                                                            const BOX2I& aRegion ) const
{
    std::vector<std::pair<SEG, int>> out;

    const BRAID_ARCS::STROKES* arcs = nullptr;

    if( !aPiece.m_fan )
    {
        auto it = m_bodyArcs.find( aRun.m_net );

        if( it != m_bodyArcs.end() && aBody < it->second.size() )
        {
            // Measured often (every chord near a fan, every fan built): kept
            std::unique_ptr<BRAID_ARCS::STROKES>& cached = m_bodyStrokes[{ aRun.m_net, aBody }];

            if( !cached )
                cached = std::make_unique<BRAID_ARCS::STROKES>( it->second[aBody] );

            arcs = cached.get();
        }
    }

    // How far the arcs bow off a chord at most: more than a few chord errors is not looked for
    const double within = 4.0 * std::max( 1, m_params.m_fan.m_chordError );

    for( int k = 0; k < aPiece.m_line.SegmentCount(); k++ )
    {
        SEG seg = aPiece.m_line.CSegment( k );

        if( !clipTo( seg, aRegion ) )
            continue;

        int bow = 0;

        // Where the body's arcs bow off this chord (most at its middle): what keeps that much
        // further from the chord keeps clear of them
        if( arcs && seg.A != seg.B )
        {
            const VECTOR2D mid = ( VECTOR2D( seg.A ) + VECTOR2D( seg.B ) ) / 2.0;
            const double   d = BRAID_ARCS::Distance( *arcs, toGrid( mid ), within );

            if( d >= 1.0 && d < within )
                bow = (int) std::ceil( d ) + 1;
        }

        out.emplace_back( seg, bow );
    }

    return out;
}


std::set<int> BRAID_BUNDLE::buildFans( const std::vector<PAD_END>& aStart,
                                       const std::vector<PAD_END>& aEnd,
                                       const std::set<int>& aStayDown )
{
    PHASE_TIMER timer( PH_FANS );

    std::set<int> surface;

    m_fanGaps.clear();

    if( m_sp.m_tangent.empty() )
        return surface;

    auto padOf =
            []( const std::vector<PAD_END>& aPads, int aNet ) -> const PAD_END*
            {
                for( const PAD_END& pad : aPads )
                {
                    if( pad.m_net == aNet )
                        return &pad;
                }

                return nullptr;
            };

    const int front = m_params.m_frontLayer;
    const int back = m_params.m_backLayer;

    for( int end = 0; end < 2; end++ )
    {
        const bool                   atEnd = end == 1;
        const std::vector<PAD_END>&  pads = atEnd ? aEnd : aStart;
        const VECTOR2D               origin = pointAt( atEnd ? m_length : 0.0, 0.0 );
        const VECTOR2D               out = atEnd ? m_sp.m_tangent.back() : -m_sp.m_tangent.front();

        std::vector<BRAID_FAN::NET_END> nets;
        BOX2I                           region( toGrid( origin ) );

        for( const RUN& run : m_runs )
        {
            const PAD_END* pad = padOf( pads, run.m_net );

            // A net leaving along the way gets its own peel there (buildPeels())
            if( !pad || ( atEnd && ExitOf( run.m_net ) ) )
                continue;

            BRAID_FAN::NET_END net;
            net.m_net = run.m_net;
            net.m_lane = atEnd ? run.m_bodyEnd : run.m_bodyStart;
            net.m_layer = ( atEnd && aStayDown.count( run.m_net ) ) ? back : front;
            net.m_pad = *pad;
            nets.push_back( net );

            region.Merge( net.m_lane );
            region.Merge( pad->m_pos );
        }

        region.Inflate( KiROUND( Width() + 6.0 * ( m_params.m_trackWidth + m_params.m_clearance ) + m_params.m_viaDiameter ) );

        // The bundle's copper near this end: the body, and at the end the start's fan too
        std::vector<COPPER> copper;

        for( const RUN& run : m_runs )
        {
            size_t body = 0;

            for( const PIECE& piece : run.m_pieces )
            {
                const size_t index = body;

                if( piece.m_kind == PIECE_KIND::TRACK && !piece.m_fan )
                    body++;

                if( piece.m_fan && atEnd == false )
                    continue;

                if( piece.m_kind == PIECE_KIND::VIA )
                {
                    if( region.Contains( piece.m_pos ) )
                        copper.push_back( { run.m_net, -1, SEG( piece.m_pos, piece.m_pos ) } );

                    continue;
                }

                // Cut to the region: a lane is the same copper near the fan however far off
                // it ends
                for( const auto& [seg, bow] : trackCopper( run, piece, index, region ) )
                    copper.push_back( { run.m_net, piece.m_layer, seg, bow } );
            }
        }

        // What the fan depends on: the same as last time, the same fan
        HASHER key;

        key.Add( toGrid( origin ) );
        key.Add( toGrid( out * 1e6 ) );
        key.Add( m_params.m_trackWidth );
        key.Add( m_params.m_clearance );
        key.Add( m_params.m_viaDiameter );
        key.Add( front );
        key.Add( back );

        // The fans' shape
        const BRAID_FAN_PARAMS& shape = m_params.m_fan;

        key.Add( (int) shape.m_style * 8 + shape.m_delta * 4 + shape.m_sharpFallback * 2
                 + shape.m_walk );
        key.Add( shape.m_minRadius );
        key.Add( KiROUND( shape.m_maxAngle * 1e6 ) );
        key.Add( KiROUND( shape.m_arcStep * 1e6 ) );
        key.Add( shape.m_chordError );
        key.Add( shape.m_minChord );
        key.Add( KiROUND( shape.m_handle * 1e6 ) );
        key.Add( KiROUND( shape.m_deltaStagger * 1e6 ) );
        key.Add( KiROUND( shape.m_cornerRadii * 1e6 ) );
        key.Add( shape.m_spacingMargin );
        key.Add( shape.m_padRun );
        key.Add( shape.m_walkSteps );
        key.Add( shape.m_walkHulls );
        key.Add( KiROUND( shape.m_walkLength * 1e6 ) );
        key.Add( shape.m_walkMargin );
        key.Add( shape.m_walkShortcuts );
        key.Add( shape.m_walkTolerance );
        key.Add( shape.m_viaFan * 2 + shape.m_viaInPad );
        key.Add( shape.m_viaFanRows );
        key.Add( shape.m_viaFanCandidates );
        key.Add( shape.m_viaFanShifts );
        key.Add( shape.m_viaFanMargin );
        key.Add( shape.m_escapeSpots );
        key.Add( shape.m_arcs );
        key.Add( m_params.m_holeClearance );

        for( const auto& [p, n] : m_params.m_pairs )
        {
            key.Add( p );
            key.Add( n );
        }
        key.Add( m_params.m_viaDrill );

        for( const BRAID_FAN::NET_END& net : nets )
        {
            key.Add( net.m_net );
            key.Add( net.m_lane );
            key.Add( net.m_layer );
            key.Add( net.m_pad.m_pos );
            key.Add( net.m_pad.m_size );
            key.Add( KiROUND( net.m_pad.m_orient * 1e6 ) );
            key.Add( net.m_pad.m_round * 4 + net.m_pad.m_onFront * 2 + net.m_pad.m_onBack );
            key.Add( net.m_pad.m_ownLayer );
        }

        for( const std::vector<PAD_END>* list : { &aStart, &aEnd } )
        {
            for( const PAD_END& pad : *list )
            {
                key.Add( pad.m_net );
                key.Add( pad.m_pos );
                key.Add( pad.m_size );
            }
        }

        for( const COPPER& c : copper )
        {
            key.Add( c.m_net );
            key.Add( c.m_layer );
            key.Add( c.m_seg.A );
            key.Add( c.m_seg.B );
            key.Add( c.m_bow );
        }

        const BRAID_BUNDLE* previous = m_params.m_previous;
        const double        reach = 2.0 * fanReach() + m_trim[end];

        // Every input, exactly: a fan is taken from another bundle only when it would come out
        // the same built here (the reach, the exact origin and way out, the region all shape it)
        for( double v : { reach, origin.x, origin.y, out.x, out.y } )
        {
            long long bits = 0;
            std::memcpy( &bits, &v, sizeof( bits ) );
            key.Add( bits );
        }

        key.Add( region.GetOrigin() );
        key.Add( region.GetEnd() );

        const HASHER exact = key;

        m_fanReused[end] = false;

        if( previous && previous->m_fanKey[end] == key.m_h )
        {
            m_fanPieces[end] = previous->m_fanPieces[end];
            m_fanHow[end] = previous->m_fanHow[end];
            m_fanExact[end] = previous->m_fanExact[end];
            m_viaFanRows[end] = previous->m_viaFanRows[end];
            m_fanReused[end] = true;
        }
        else if( ( m_fanKey[end] != key.m_h || m_fanHow[end].empty() ) && previous
                 && previous->m_altFanExact[end] == exact.m_h )
        {
            m_fanPieces[end] = previous->m_altFanPieces[end];
            m_fanHow[end] = previous->m_altFanHow[end];
            m_viaFanRows[end] = previous->m_altViaFanRows[end];
            m_fanExact[end] = exact.m_h;
            m_fanReused[end] = true;
        }
        else if( m_fanKey[end] != key.m_h || m_fanHow[end].empty() )
        {
            m_fanExact[end] = exact.m_h;

            BRAID_FAN fan( m_params, origin, out );

            // As far as a fan reaches: the pads trimFor() looks at, from a body cut back as far
            // as it may be; further is a long way across the board, not a fan
            fan.SetReach( 2.0 * fanReach() + m_trim[end] );
            fan.SetRegion( region );

            for( const std::vector<PAD_END>* list : { &aStart, &aEnd } )
            {
                for( const PAD_END& pad : *list )
                    fan.AddPad( pad );
            }

            for( const COPPER& c : copper )
                fan.AddCopper( c );

            m_fanPieces[end].clear();
            m_fanHow[end].clear();

            for( BRAID_FAN::RESULT& result : fan.Build( nets ) )
            {
                m_fanHow[end].emplace_back( result.m_net, result.m_how );
                m_fanPieces[end].emplace_back( result.m_net, std::move( result.m_pieces ) );
            }

            m_viaFanRows[end] = fan.ViaFanRows();

            m_fanProbes += fan.Probes();
            m_probes += fan.Probes();
        }

        m_fanKey[end] = key.m_h;

        // Into the runs: the start's pieces pad first, before the body; the end's after it
        for( size_t i = 0; i < m_fanHow[end].size(); i++ )
        {
            const int net = m_fanHow[end][i].first;
            FAN_HOW   how = m_fanHow[end][i].second;
            RUN*      run = nullptr;

            for( RUN& r : m_runs )
            {
                if( r.m_net == net )
                    run = &r;
            }

            if( !run )
                continue;

            const bool down = atEnd && aStayDown.count( net );

            if( down && ( how == FAN_HOW::NONE || how == FAN_HOW::HOP ) )
                surface.insert( net );

            if( down && how != FAN_HOW::NONE && how != FAN_HOW::HOP )
                how = FAN_HOW::DOWN;

            ( atEnd ? run->m_endFan : run->m_startFan ) = how;

            if( how == FAN_HOW::NONE )
            {
                m_fanGaps.push_back( { net, atEnd, atEnd ? run->m_bodyEnd : run->m_bodyStart,
                                       atEnd ? run->m_endPad : run->m_startPad } );
                continue;
            }

            std::vector<PIECE> pieces = m_fanPieces[end][i].second;

            if( !atEnd )
            {
                std::reverse( pieces.begin(), pieces.end() );

                for( PIECE& piece : pieces )
                    piece.m_line = piece.m_line.Reverse();

                run->m_pieces.insert( run->m_pieces.begin(), pieces.begin(), pieces.end() );
            }
            else
            {
                run->m_pieces.insert( run->m_pieces.end(), pieces.begin(), pieces.end() );
            }
        }
    }

    return surface;
}


void BRAID_BUNDLE::geometry( const std::vector<VECTOR2D>& aSpine )
{
    PHASE_TIMER timer( PH_GEOMETRY );

    m_problems.clear();
    m_fits = true;

    std::vector<std::pair<int, int>> sharpened;

    roundPath( aSpine, m_sp, &sharpened );

    m_roundedSpine.clear();

    for( const VECTOR2D& p : m_sp.m_pts )
        m_roundedSpine.push_back( toGrid( p ) );

    m_length = m_sp.Length();
    m_runway = std::max( 2.0 * m_pitch, HalfWidth() );

    // Straight stretches of the rounded spine: a window or a spread's ramp on a straight keeps
    // lane-space distances true distances
    m_straights.clear();

    for( size_t j = 0; j < m_sp.m_onArc.size(); j++ )
    {
        if( m_sp.m_onArc[j] )
            continue;

        if( !m_straights.empty()
            && std::abs( m_straights.back().m_s1 - m_sp.m_cum[j] ) < S_EPSILON )
        {
            m_straights.back().m_s1 = m_sp.m_cum[j + 1];
        }
        else
        {
            m_straights.push_back( { m_sp.m_cum[j], m_sp.m_cum[j + 1] } );
        }
    }

    // (hero finding 4) The ramps' and the stage windows' measure of length: a corner counts
    // for as much of its arclength as its inside lane at the widest keeps of the radius.  Lanes
    // open, close and cross anywhere, straight or curved; a corner only makes them longer
    m_sp.m_us.clear();
    m_sp.m_ucum.clear();
    m_rampBarriers.clear();

    if( m_length > 0.0 )
    {
        // Per segment its weight: 1 on a straight, on a corner the share its inside lane at the
        // widest keeps of the radius
        std::vector<double> segW( m_sp.m_onArc.size(), 1.0 );

        for( size_t j = 0; j < m_sp.m_onArc.size(); j++ )
        {
            if( !m_sp.m_onArc[j] )
                continue;

            const PATH::ARC* arc = m_sp.ArcAt( ( m_sp.m_cum[j] + m_sp.m_cum[j + 1] ) / 2.0 );

            // A corner left as chords (sharpened) has miters, not one radius: no ramp crosses it
            if( !arc )
            {
                m_rampBarriers.push_back( { m_sp.m_cum[j], m_sp.m_cum[j + 1] } );
                segW[j] = MIN_RAMP_WEIGHT;
                continue;
            }

            const double keep = 1.0 - HalfWidth() / std::max( 1.0, arc->m_radius );

            segW[j] = std::clamp( CORNER_RAMP_SHARE * keep * keep, MIN_RAMP_WEIGHT, 1.0 );
        }

        m_sp.m_us = m_sp.m_cum;
        m_sp.m_ucum = { 0.0 };

        for( size_t j = 0; j < segW.size(); j++ )
        {
            m_sp.m_ucum.push_back( m_sp.m_ucum.back()
                                   + segW[j] * ( m_sp.m_cum[j + 1] - m_sp.m_cum[j] ) );
        }
    }

    // The fit leaves room for every corner; this is only ever rounding's slack
    for( const auto& [a, b] : sharpened )
        addProblem( PROBLEM_KIND::CORNER, m_sp.m_cum[a], m_sp.m_cum[b] );

    probeObstacles();
    findUnderpasses();
}


void BRAID_BUNDLE::flagCuts( const std::vector<VECTOR2D>& aCuts,
                             const std::vector<VECTOR2D>& aLoops )
{
    const double half = Width() / 2.0;

    std::vector<SPAN> spans;

    // A dropped vertex the spine still passes within half a width of (a twin of its
    // neighbour, a hair's zigzag) is no news; one it passes far from is, as is every loop cut
    for( const VECTOR2D& c : aCuts )
    {
        double       d = 0.0;
        const double s = m_sp.ArclengthAt( c, &d );

        if( d > half )
            spans.push_back( { std::max( 0.0, s - half ), std::min( m_length, s + half ) } );
    }

    for( const VECTOR2D& c : aLoops )
    {
        const double s = m_sp.ArclengthAt( c );
        spans.push_back( { std::max( 0.0, s - half ), std::min( m_length, s + half ) } );
    }

    std::sort( spans.begin(), spans.end(),
               []( const SPAN& aA, const SPAN& aB )
               {
                   return aA.m_s0 < aB.m_s0;
               } );

    std::vector<SPAN> merged;

    for( const SPAN& span : spans )
    {
        if( !merged.empty() && span.m_s0 <= merged.back().m_s1 )
            merged.back().m_s1 = std::max( merged.back().m_s1, span.m_s1 );
        else
            merged.push_back( span );
    }

    for( const SPAN& span : merged )
        addProblem( PROBLEM_KIND::CORNER, span.m_s0, span.m_s1 );
}


void BRAID_BUNDLE::roundPath( const std::vector<VECTOR2D>& aSpine, PATH& aPath,
                              std::vector<std::pair<int, int>>* aSharpened ) const
{
    aPath = PATH();
    aPath.m_pts = { aSpine.front() };

    // Arcs: each corner's arc, and per segment the corner it is a chord of (-1: none)
    std::vector<PATH::ARC> corners;
    std::vector<int>       cornerOf;
    int                    corner = -1;

    auto append =
            [&]( const VECTOR2D& aP, bool aArc )
            {
                if( ( aP - aPath.m_pts.back() ).EuclideanNorm() < 1.0 )
                    return;

                aPath.m_pts.push_back( aP );
                aPath.m_onArc.push_back( aArc );
                cornerOf.push_back( aArc ? corner : -1 );
            };

    const size_t last = aSpine.size() - 1;

    // Each corner's own tangent length; the fit gives every one its room on both segments
    std::vector<double> tangents( aSpine.size(), 0.0 );

    for( size_t i = 1; i < last; i++ )
        tangents[i] = tangentOf( turnAt( aSpine, i ), m_radius );

    // (hero finding 8) A gentle bend rounded at the bundle's least radius is a corner to the
    // eye: its arc a fraction of a millimetre.  A corner whose arc would be shorter than
    // GENTLE_ARC_WIDTHS bundle widths takes a radius that makes it that long, as far as half
    // the straight left on each side of it allows (the other half is its neighbour's), never
    // less than the least radius.  Not with stages: their windows stand on the straights, and
    // a bundle with stages is rounded for its spread width, its radius larger already; nor with
    // nets leaving along the way, whose peels turn out of the lanes there.
    std::vector<double> gentle( aSpine.size(), 0.0 );
    const bool          gentleOn = m_plan && m_plan->StageCount() == 0 && !m_peelOn;

    for( size_t i = 1; i < last; i++ )
    {
        const double theta = turnAt( aSpine, i );

        if( theta < 1e-3 || theta > M_PI - 1e-3 )
            continue;

        const double slackIn = ( aSpine[i] - aSpine[i - 1] ).EuclideanNorm() - tangents[i - 1]
                               - tangents[i];
        const double slackOut = ( aSpine[i + 1] - aSpine[i] ).EuclideanNorm() - tangents[i]
                                - tangents[i + 1];
        const double room = tangents[i] + 0.5 * std::max( 0.0, std::min( slackIn, slackOut ) );
        const double want = GENTLE_ARC_WIDTHS * Width() / theta;

        // (a turn whose arc at the least radius is long enough already keeps it: the straights
        // between are what the stages stand on)
        if( gentleOn && want > m_radius && m_radius * theta < GENTLE_ARC_WIDTHS * Width() )
            gentle[i] = std::min( tangentOf( theta, want ), room );
    }

    for( size_t i = 1; i < last; i++ )
    {
        VECTOR2D tin = unit( aSpine[i] - aSpine[i - 1] );
        VECTOR2D tout = unit( aSpine[i + 1] - aSpine[i] );
        double   theta = std::acos( std::clamp( tin.Dot( tout ), -1.0, 1.0 ) );
        double   side = cross( tin, tout ) > 0.0 ? 1.0 : -1.0;

        if( theta > M_PI - 1e-6 )
        {
            // A reversal cannot be rounded at all
            append( aSpine[i], false );

            if( aSharpened )
                aSharpened->emplace_back( (int) aPath.m_pts.size() - 1, (int) aPath.m_pts.size() - 1 );

            continue;
        }

        const double availIn = ( aSpine[i] - aSpine[i - 1] ).EuclideanNorm() - tangents[i - 1];
        const double availOut = ( aSpine[i + 1] - aSpine[i] ).EuclideanNorm() - tangents[i + 1];
        const double avail = std::max( 0.0, std::min( availIn, availOut ) );

        double radius = m_radius;
        double tangent = tangents[i];
        bool   sharpened = false;

        if( tangent > avail + FIT_SLACK )
        {
            tangent = avail;
            radius = tangent / std::tan( theta / 2.0 );
            sharpened = true;
        }
        else if( gentle[i] > tangent + 1.0 )
        {
            tangent = gentle[i];
            radius = tangent / std::tan( theta / 2.0 );
        }

        VECTOR2D a = aSpine[i] - tin * tangent;
        VECTOR2D b = aSpine[i] + tout * tangent;
        VECTOR2D centre = a + leftNormal( tin ) * ( side * radius );
        // A turn a whole number of steps (a detour's ramp) must not get a chord more or less
        // for the noise in where it was computed
        // Chords as fine as the chord error asks for the outermost lane, on the outside of
        // the turn
        const double step = m_params.m_fan.ChordAngle( radius + HalfWidth() );
        int          steps = std::max( 1, (int) std::ceil( theta / step - 1e-6 ) );

        append( a, false );
        int first = (int) aPath.m_pts.size() - 1;

        // An arc whose every lane keeps a radius (a sharpened corner may not) is kept as one
        corner = -1;

        if( m_params.m_fan.m_arcs && radius > HalfWidth() + 1.0 )
        {
            corner = (int) corners.size();
            corners.push_back( { 0.0, 0.0, centre, a - centre, radius, side * theta } );
        }

        for( int k = 1; k < steps; k++ )
            append( centre + rotate( a - centre, side * theta * k / steps ), true );

        append( b, true );

        if( sharpened && aSharpened )
            aSharpened->emplace_back( first, (int) aPath.m_pts.size() - 1 );
    }

    append( aSpine.back(), false );

    // A segment shorter than its two corners' inside offsets take (the outermost lane's, at its
    // widest) would fold the lanes there: where two fillets meet a hair apart, say.  Its two
    // ends become one point where the segments either side of it meet, so neither of them
    // turns: a long straight after the hair must not tilt with it, or what it passes far off
    // moves with an edit far away.  Where they do not meet near it, midway; the spine moves by
    // a fraction of that hair.
    const double half = HalfWidth();

    auto turnTan =
            [&]( size_t aI )
            {
                if( aI == 0 || aI + 1 >= aPath.m_pts.size() )
                    return 0.0;

                const VECTOR2D tin = unit( aPath.m_pts[aI] - aPath.m_pts[aI - 1] );
                const VECTOR2D tout = unit( aPath.m_pts[aI + 1] - aPath.m_pts[aI] );
                const double   theta = std::acos( std::clamp( tin.Dot( tout ), -1.0, 1.0 ) );

                return std::tan( std::min( theta, M_PI - 1e-3 ) / 2.0 );
            };

    for( size_t j = 1; j + 2 < aPath.m_pts.size(); )
    {
        const double length = ( aPath.m_pts[j + 1] - aPath.m_pts[j] ).EuclideanNorm();

        if( length >= half * ( turnTan( j ) + turnTan( j + 1 ) ) )
        {
            j++;
            continue;
        }

        const VECTOR2D d0 = aPath.m_pts[j] - aPath.m_pts[j - 1];
        const VECTOR2D d1 = aPath.m_pts[j + 2] - aPath.m_pts[j + 1];
        const double   den = cross( d0, d1 );
        VECTOR2D       merged = ( aPath.m_pts[j] + aPath.m_pts[j + 1] ) / 2.0;

        if( den != 0.0 )
        {
            const double   u = cross( aPath.m_pts[j + 1] - aPath.m_pts[j], d1 ) / den;
            const VECTOR2D meet = aPath.m_pts[j] + d0 * u;

            if( ( meet - merged ).EuclideanNorm() <= length )
                merged = meet;
        }

        aPath.m_pts[j] = merged;
        aPath.m_pts.erase( aPath.m_pts.begin() + j + 1 );
        aPath.m_onArc.erase( aPath.m_onArc.begin() + j );
        cornerOf.erase( cornerOf.begin() + j );

        if( aSharpened )
        {
            for( auto& [a, b] : *aSharpened )
            {
                a -= a > (int) j ? 1 : 0;
                b -= b > (int) j ? 1 : 0;
            }
        }

        j = std::max<size_t>( 1, j - 1 );
    }

    aPath.m_cum = { 0.0 };

    for( size_t j = 0; j + 1 < aPath.m_pts.size(); j++ )
    {
        VECTOR2D d = aPath.m_pts[j + 1] - aPath.m_pts[j];
        aPath.m_tangent.push_back( unit( d ) );
        aPath.m_normal.push_back( leftNormal( aPath.m_tangent.back() ) );
        aPath.m_cum.push_back( aPath.m_cum.back() + d.EuclideanNorm() );
    }

    // The corners kept as arcs: each run of one corner's chords whose ends are still its arc's
    // (a hair merged next to it moves them: that corner stays chords)
    for( size_t j = 0; j < cornerOf.size(); )
    {
        const int c = cornerOf[j];
        size_t    k = j;

        while( k < cornerOf.size() && cornerOf[k] == c )
            k++;

        if( c >= 0 )
        {
            PATH::ARC       arc = corners[c];
            const VECTOR2D  from = arc.m_centre + arc.m_from;
            const VECTOR2D  to = arc.m_centre + rotate( arc.m_from, arc.m_sweep );

            // ...and the segments either side of it are tangent to it: a lane's offset point at
            // its end is then on both (else that corner and its neighbours' miters disagree)
            auto tangentTo =
                    [&]( const VECTOR2D& aRadial, size_t aSeg )
                    {
                        if( aSeg >= aPath.m_tangent.size() )
                            return true;

                        const VECTOR2D r = unit( aRadial );
                        const VECTOR2D t = arc.m_sweep > 0.0 ? VECTOR2D( -r.y, r.x )
                                                             : VECTOR2D( r.y, -r.x );
                        const VECTOR2D& s = aPath.m_tangent[aSeg];

                        return t.Dot( s ) > 0.0 && std::abs( cross( t, s ) ) < 1e-6;
                    };

            if( ( aPath.m_pts[j] - from ).EuclideanNorm() < 1e-3
                && ( aPath.m_pts[k] - to ).EuclideanNorm() < 1e-3
                && ( j == 0 || tangentTo( arc.m_from, j - 1 ) )
                && tangentTo( rotate( arc.m_from, arc.m_sweep ), k ) )
            {
                arc.m_s0 = aPath.m_cum[j];
                arc.m_s1 = aPath.m_cum[k];
                aPath.m_arcs.push_back( arc );
            }
        }

        j = k;
    }
}


void BRAID_BUNDLE::cutLoops( std::vector<VECTOR2D>& aSpine, std::vector<VECTOR2D>& aCuts,
                             std::vector<VECTOR2D>& aLoops ) const
{
    const double width = Width();

    for( int iter = 0; iter < MAX_LOOP_CUTS; iter++ )
    {
        if( aSpine.size() < 3 )
            return;

        PATH path;
        roundPath( aSpine, path, nullptr );

        const double length = path.Length();

        if( length <= 0.0 )
            return;

        // Samples a quarter width apart: two stretches that cross or touch have samples
        // closer than a width.  Within half a turn of each other along the spine, the
        // curvature alone keeps two samples a width apart.
        const int    n = std::clamp( (int) std::ceil( length / ( width / 4.0 ) ), 1, 1500 );
        const double ds = length / n;
        const double reach = M_PI * m_radius + ds;

        std::vector<VECTOR2D> pts;

        for( int i = 0; i <= n; i++ )
            pts.push_back( path.PointAt( ds * i, 0.0 ) );

        int first = -1;
        int last = -1;

        for( int i = 0; i <= n && first < 0; i++ )
        {
            for( int j = n; ( j - i ) * ds > reach; j-- )
            {
                if( ( pts[i] - pts[j] ).EuclideanNorm() < width - 1.0 )
                {
                    first = i;
                    last = j;
                    break;
                }
            }
        }

        if( first < 0 )
            return;

        // The loop between goes: straight across from the first sample that comes back to
        // the last one it comes back to
        const double s0 = ds * first;
        const double s1 = ds * last;

        std::vector<VECTOR2D> kept;

        auto at =
                [&]( size_t aV )
                {
                    if( aV == 0 )
                        return 0.0;

                    if( aV + 1 == aSpine.size() )
                        return length;

                    return path.ArclengthAt( aSpine[aV] );
                };

        for( size_t v = 0; v < aSpine.size(); v++ )
        {
            if( at( v ) < s0 )
                kept.push_back( aSpine[v] );
        }

        kept.push_back( pts[first] );
        kept.push_back( pts[last] );

        for( size_t v = 0; v < aSpine.size(); v++ )
        {
            if( at( v ) > s1 )
                kept.push_back( aSpine[v] );
        }

        aLoops.push_back( ( pts[first] + pts[last] ) / 2.0 );
        aSpine = std::move( kept );
        fitSpine( aSpine, m_radius, &aCuts );
    }

    // Still coming back on itself: straight from start to end
    if( aSpine.size() > 2 )
    {
        aLoops.push_back( aSpine[aSpine.size() / 2] );
        aSpine = { aSpine.front(), aSpine.back() };
    }
}


void BRAID_BUNDLE::spreadUnsettled( const std::vector<VECTOR2D>& aSpine,
                                    const std::vector<VECTOR2D>& aCuts,
                                    const std::vector<VECTOR2D>& aLoops )
{
    // (trial finding 7) The spreads did not settle: the lanes spread where the vias stand now
    // all the same, the windows kept where they are, so the lanes keep their spacing at every
    // via.  What those spreads run into is the probes' to report; the vias they were not made
    // for in the rounds, and spreads running into an end the body was not cut for, are
    // UNSETTLED problems.  build() keeps this or one pitch throughout, whichever has fewer.
    std::vector<SPAN> uncovered;
    std::vector<SPAN> snapped;

    for( const SPAN& want : viaFlats() )
    {
        bool inside = false;

        for( const SPREAD& z : m_spreads )
            inside |= z.m_s0 <= want.m_s0 + S_EPSILON && want.m_s1 <= z.m_s1 + S_EPSILON;

        if( !inside )
            uncovered.push_back( want );

        snapped.push_back( { ( std::floor( want.m_s0 / m_step ) - 1.0 ) * m_step,
                             ( std::ceil( want.m_s1 / m_step ) + 1.0 ) * m_step } );
    }

    if( !uncovered.empty() )
    {
        const std::vector<WINDOW> windows = m_windows;
        const std::vector<WINDOW> base = m_baseWindows;
        const std::vector<NUDGE_NOTE> notes = m_nudgeNotes;
        const double              overrun = m_overrun;
        std::vector<PROBLEM>      overruns;

        for( const PROBLEM& problem : m_problems )
        {
            if( problem.m_kind == PROBLEM_KIND::OVERRUN )
                overruns.push_back( problem );
        }

        m_spreads = spreadsFor( snapped );
        geometry( aSpine );
        flagCuts( aCuts, aLoops );
        layoutWindows();
        m_windows = windows;
        m_baseWindows = base;
        m_nudgeNotes = notes;
        m_overrun = overrun;

        for( const PROBLEM& problem : overruns )
            addProblem( problem.m_kind, problem.m_s0, problem.m_s1 );
    }

    for( const SPAN& want : uncovered )
        addProblem( PROBLEM_KIND::UNSETTLED, want.m_s0, want.m_s1 );

    for( const SPREAD& z : m_spreads )
    {
        if( !std::isfinite( z.m_s0 ) && !m_params.m_spreadEnds[0] )
            addProblem( PROBLEM_KIND::UNSETTLED, 0.0, std::min( z.m_s1, m_length ) );

        if( !std::isfinite( z.m_s1 ) && !m_params.m_spreadEnds[1] )
            addProblem( PROBLEM_KIND::UNSETTLED, std::max( z.m_s0, 0.0 ), m_length );
    }

    // Unsettled with nothing to point at: the whole body
    if( countProblems( PROBLEM_KIND::UNSETTLED ) == 0 )
        addProblem( PROBLEM_KIND::UNSETTLED, 0.0, m_length );
}


int BRAID_BUNDLE::countProblems( PROBLEM_KIND aKind ) const
{
    int count = 0;

    for( const PROBLEM& problem : m_problems )
    {
        if( problem.m_kind == aKind )
            count++;
    }

    return count;
}


bool BRAID_BUNDLE::detourAll( std::vector<VECTOR2D>& aSpine )
{
    PHASE_TIMER timer( PH_DETOUR );

    m_deflections.clear();

    if( !m_params.m_trackBlocked )
        return false;

    std::vector<SPAN> both;

    for( const PROBLEM& problem : m_problems )
    {
        if( problem.m_kind == PROBLEM_KIND::BLOCKED_BOTH )
            both.push_back( { problem.m_s0, problem.m_s1 } );
    }

    std::sort( both.begin(), both.end(),
               []( const SPAN& aA, const SPAN& aB )
               {
                   return aA.m_s0 < aB.m_s0;
               } );

    // Stretches closer than the joining distance are one obstacle
    const double      join = JOIN_DETOUR_WIDTHS * TightWidth();
    std::vector<SPAN> obstacles;

    for( const SPAN& span : both )
    {
        if( !obstacles.empty() && span.m_s0 - obstacles.back().m_s1 < join )
            obstacles.back().m_s1 = std::max( obstacles.back().m_s1, span.m_s1 );
        else
            obstacles.push_back( span );
    }

    // From the end back: a detour changes the spine from a little before its obstacle on, so
    // every obstacle before it is still where it was found.  What lies inside a detour's
    // checked stretch is passed already.
    bool   changed = false;
    double floor = std::numeric_limits<double>::max();

    for( int i = (int) obstacles.size() - 1; i >= 0; i-- )
    {
        SPAN span = obstacles[i];

        if( span.m_s0 >= floor )
            continue;

        span.m_s1 = std::min( span.m_s1, floor );

        double lo = 0.0;

        if( deflect( aSpine, span, lo ) )
        {
            changed = true;
            floor = lo;
        }
    }

    std::reverse( m_deflections.begin(), m_deflections.end() );
    return changed;
}


bool BRAID_BUNDLE::deflect( std::vector<VECTOR2D>& aSpine, const SPAN& aSpan, double& aLo,
                            bool aCombined )
{
    // Detours are for the bundle where no via is near: its width and pitch there.  Corners are
    // rounded for the widest bundle wherever they are.
    const std::vector<double> cum = arclengths( aSpine );
    const double              total = cum.back();
    const double              width = TightWidth();
    const double              pitch = m_tight;
    const double              limit = MAX_DEFLECT_WIDTHS * width;
    const double              step = pitch / 2.0;
    const double              radius = m_radius;
    const VECTOR2D            middle = m_sp.PointAt( ( aSpan.m_s0 + aSpan.m_s1 ) / 2.0, 0.0 );

    // Where the obstacle lies on the control points.  On a rounded corner it is beside the
    // corner's vertex, which then moves with the detour.
    double c0 = arclengthOf( aSpine, cum, m_sp.PointAt( aSpan.m_s0, 0.0 ) );
    double c1 = arclengthOf( aSpine, cum, m_sp.PointAt( aSpan.m_s1, 0.0 ) );

    if( c0 > c1 )
        std::swap( c0, c1 );

    // The smallest shift on each side that leaves the bundle open on at least one layer over
    // the obstacle and a pitch either side, following the rounded spine (around its corners
    // too).  Probed there and nowhere else.
    double smallest[2] = { -1.0, -1.0 };

    for( double d = step; d <= limit + S_EPSILON && ( smallest[0] < 0.0 || smallest[1] < 0.0 );
         d += step )
    {
        for( int side = 0; side < 2; side++ )
        {
            // (hero finding 3) Around both: the front layer open too over the widened obstacle
            if( smallest[side] < 0.0
                && !blockedBoth( m_sp, aSpan.m_s0 - pitch, aSpan.m_s1 + pitch,
                                 side == 0 ? d : -d )
                && ( !aCombined
                     || frontBlocked( m_sp, aSpan.m_s0 - pitch, aSpan.m_s1 + pitch, nullptr,
                                      side == 0 ? d : -d ) <= 0.0 ) )
            {
                smallest[side] = d;
            }
        }
    }

    // The caller's hint for this obstacle, if any: its side wins unless the other is better by
    // more than the hysteresis
    int    hinted = -1;
    double nearest = width;

    for( const PARAMS::DETOUR_HINT& hint : m_params.m_detourHints )
    {
        const double d = ( VECTOR2D( hint.m_at ) - middle ).EuclideanNorm();

        if( d < nearest )
        {
            nearest = d;
            hinted = hint.m_side > 0 ? 0 : 1;
        }
    }

    // Each side's smallest shift, then a pitch and two further, should the smallest not do
    // once the detour is rounded; the smaller first, left first on a tie
    struct SHIFT_TRY
    {
        double m_key;
        int    m_side;
        double m_shift;
    };

    std::vector<SHIFT_TRY> candidates;

    for( int side = 0; side < 2; side++ )
    {
        if( smallest[side] < 0.0 )
            continue;

        for( int k = 0; k < 3; k++ )
        {
            const double d = smallest[side] + k * pitch;

            if( d > limit + S_EPSILON )
                break;

            const double key = d - ( side == hinted ? DETOUR_HYSTERESIS_WIDTHS * width : 0.0 );
            candidates.push_back( { key, side, side == 0 ? d : -d } );
        }
    }

    std::stable_sort( candidates.begin(), candidates.end(),
                      []( const SHIFT_TRY& aA, const SHIFT_TRY& aB )
                      {
                          return std::tie( aA.m_key, aA.m_side ) < std::tie( aB.m_key, aB.m_side );
                      } );

    // The tangent length the rounding takes at vertex aV of aSpine
    auto cornerAt =
            [&]( size_t aV )
            {
                if( aV == 0 || aV + 1 >= aSpine.size() )
                    return 0.0;

                return radius * std::tan( std::min( turnAt( aSpine, aV ), M_PI - 1e-3 ) / 2.0 );
            };

    // The point at arclength aC along aSpine, and the left normal there
    auto pointOn =
            [&]( double aC, VECTOR2D* aNormal )
            {
                const int      i = segmentAt( cum, aC );
                const VECTOR2D t = unit( aSpine[i + 1] - aSpine[i] );

                if( aNormal )
                    *aNormal = leftNormal( t );

                return aSpine[i] + t * ( aC - cum[i] );
            };

    // Where a ramp at aAngle to the spine leaves it before aRun (aDir -1) or rejoins it after
    // (aDir +1); -1 past either end.  A ramp end too close to the next vertex out for both
    // corners to round in full goes to that vertex instead: the ramp leaves from the corner.
    auto rampEnd =
            [&]( double aRun, double aShift, double aAngle, double aDir )
            {
                double c = aRun + aDir * std::abs( aShift ) / std::tan( aAngle );

                if( c < 0.0 || c > total )
                    return -1.0;

                const int    seg = segmentAt( cum, c );
                const size_t v = aDir < 0.0 ? seg : seg + 1;
                const double own = radius * std::tan( aAngle / 2.0 );
                const bool   end = v == 0 || v + 1 == aSpine.size();
                const double need = end ? own : 2.0 * std::max( own, cornerAt( v ) );

                if( std::abs( c - cum[v] ) < need )
                    c = cum[v];

                return c;
            };

    // The detour: the spine to aA, a ramp to the spine shifted aShift sideways from aRun0 to
    // aRun1 (each corner on that stretch moved out or in by its miter), a ramp back to the
    // spine at aB, and the rest of the spine.  Vertices under a ramp go.  Empty when the
    // shifted stretch would fold.
    // A detour with no room to ramp back before the spine's end (aB past it) runs shifted to
    // the end, and the fan starts from there; so at the start (aA before it)
    auto detour =
            [&]( double aA, double aRun0, double aRun1, double aB, double aShift )
            {
                const bool openStart = aA <= 0.0 && aRun0 <= 0.0;
                const bool openEnd = aB >= total && aRun1 >= total;

                std::vector<VECTOR2D> pts;

                auto push =
                        [&]( const VECTOR2D& aP )
                        {
                            if( pts.empty() || ( aP - pts.back() ).EuclideanNorm() >= 1.0 )
                                pts.push_back( aP );
                        };

                std::vector<VECTOR2D> base;
                std::vector<VECTOR2D> shifted;
                VECTOR2D              n;

                base.push_back( pointOn( aRun0, &n ) );
                shifted.push_back( base.back() + n * aShift );

                for( size_t i = 1; i + 1 < aSpine.size(); i++ )
                {
                    if( cum[i] <= aRun0 || cum[i] >= aRun1 )
                        continue;

                    const VECTOR2D n0 = leftNormal( unit( aSpine[i] - aSpine[i - 1] ) );
                    const VECTOR2D n1 = leftNormal( unit( aSpine[i + 1] - aSpine[i] ) );
                    const double   k = 1.0 + n0.Dot( n1 );

                    if( k < 0.1 )
                        return std::vector<VECTOR2D>();

                    base.push_back( aSpine[i] );
                    shifted.push_back( aSpine[i] + ( n0 + n1 ) / k * aShift );
                }

                base.push_back( pointOn( aRun1, &n ) );
                shifted.push_back( base.back() + n * aShift );

                for( size_t j = 0; j + 1 < base.size(); j++ )
                {
                    const VECTOR2D along = base[j + 1] - base[j];

                    if( along.EuclideanNorm() >= 1.0
                        && ( shifted[j + 1] - shifted[j] ).Dot( along ) <= 0.0 )
                    {
                        return std::vector<VECTOR2D>();
                    }
                }

                if( !openStart )
                {
                    for( size_t i = 0; i < aSpine.size() && cum[i] <= aA + 1.0; i++ )
                        push( aSpine[i] );

                    push( pointOn( aA, nullptr ) );
                }

                for( const VECTOR2D& p : shifted )
                    push( p );

                if( !openEnd )
                {
                    push( pointOn( aB, nullptr ) );

                    for( size_t i = 0; i < aSpine.size(); i++ )
                    {
                        if( cum[i] >= aB - 1.0 )
                            push( aSpine[i] );
                    }
                }

                return pts;
            };

    // (hero finding 3) The front layer blocked near the obstacle on the spine as it is, besides
    // the obstacle (found once, when a detour is first checked), and the least worse detour
    std::optional<double> before;
    double                worseCost = std::numeric_limits<double>::max();
    std::vector<double>   worseHits;

    for( const SHIFT_TRY& candidate : candidates )
    {
        const double shift = candidate.m_shift;

        // Ramps as shallow as allowed while their two rounded corners still fit on them; when
        // that does not fit before an end or a corner, steeper; then with a shorter lead
        double base = MAX_RAMP_ANGLE;

        while( base > MIN_RAMP_ANGLE
               && std::abs( shift ) / std::sin( base ) < 2.0 * radius * std::tan( base / 2.0 ) )
        {
            base *= 0.8;
        }

        if( base <= MIN_RAMP_ANGLE )
            continue;

        std::vector<double> angles = { base };

        for( double steeper : { 2.0 * M_PI / 9.0, 5.0 * M_PI / 18.0, M_PI / 3.0 } )
        {
            if( steeper > base
                && std::abs( shift ) / std::sin( steeper ) >= 2.0 * radius * std::tan( steeper / 2.0 ) )
            {
                angles.push_back( steeper );
            }
        }

        int checked = 0;

        for( double lead : { pitch, pitch / 2.0 } )
        {
            for( size_t i = 0; i < angles.size() && checked < MAX_CHECKS_PER_SHIFT; i++ )
            {
                for( size_t o = 0; o < angles.size() && checked < MAX_CHECKS_PER_SHIFT; o++ )
                {
                    // The rounded corner at each end of the shifted stretch takes this much of
                    // it, so it starts that much early to be at full shift by the stretch probed
                    double run0 = c0 - lead - radius * std::tan( angles[i] / 2.0 );
                    double run1 = c1 + lead + radius * std::tan( angles[o] / 2.0 );
                    double a = run0 <= 0.0 ? -1.0 : rampEnd( run0, shift, angles[i], -1.0 );
                    double b = run1 >= total ? -1.0 : rampEnd( run1, shift, angles[o], 1.0 );

                    // No room for a ramp before an end: the body runs shifted to that end, and
                    // its fan starts from the shifted end (only the ramp's angle tried, once)
                    if( a < 0.0 )
                    {
                        if( i > 0 )
                            continue;

                        a = run0 = 0.0;
                    }

                    if( b < 0.0 )
                    {
                        if( o > 0 )
                            continue;

                        b = run1 = total;
                    }

                    std::vector<VECTOR2D> pts = detour( a, run0, run1, b, shift );

                    // A detour the bundle cannot bend to without dropping a vertex is no detour
                    if( pts.size() < 2 || fitSpine( pts, radius, nullptr ) > 0 )
                        continue;

                    // Kept when the bundle along it, from before its ramp in to after its ramp
                    // out, is nowhere blocked on both layers: probed there only
                    PATH trial;
                    roundPath( pts, trial, nullptr );

                    const VECTOR2D from = a <= 0.0 ? pts.front() : pointOn( a, nullptr );
                    const VECTOR2D to = b >= total ? pts.back() : pointOn( b, nullptr );
                    const double   lo = std::max( 0.0, trial.ArclengthAt( from ) - 2.0 * radius );
                    const double   hi = std::min( trial.Length(),
                                                  trial.ArclengthAt( to ) + 2.0 * radius );

                    checked++;

                    if( blockedBoth( trial, lo, hi, 0.0 ) )
                        continue;

                    // (hero finding 3) ... and when it runs into nothing on the front layer that
                    // the spine did not (another hole, a part): else an underpass, two vias a
                    // net, is the price.  The least such is kept for a combined try.
                    if( !before )
                    {
                        const double s0 = m_sp.ArclengthAt( from ) - 2.0 * radius;
                        const double s1 = m_sp.ArclengthAt( to ) + 2.0 * radius;

                        before = std::max( 0.0, frontBlocked( m_sp, s0, s1 )
                                                        - ( aSpan.m_s1 - aSpan.m_s0 ) );
                    }

                    std::vector<SPAN> hits;
                    const double      cost = frontBlocked( trial, lo, hi, &hits );

                    if( cost > *before + 2.0 * m_step )
                    {
                        if( cost < worseCost )
                        {
                            worseCost = cost;
                            worseHits.clear();

                            for( const SPAN& hit : hits )
                            {
                                worseHits.push_back( m_sp.ArclengthAt( trial.PointAt( hit.m_s0, 0.0 ) ) );
                                worseHits.push_back( m_sp.ArclengthAt( trial.PointAt( hit.m_s1, 0.0 ) ) );
                            }
                        }

                        continue;
                    }

                    aSpine = std::move( pts );
                    m_sp = std::move( trial );
                    m_length = m_sp.Length();
                    m_deflections.push_back( { toGrid( from ), toGrid( to ), shift,
                                               toGrid( middle ) } );
                    aLo = lo;
                    return true;
                }
            }
        }
    }

    // (hero finding 3) Every detour ran into something on the front layer the spine did not:
    // once, one detour around both, the obstacle widened over what the least worse one hit
    // (only what lies near it on the spine).  Else the spot stays blocked (reported), not a
    // detour into worse trouble.
    if( !aCombined && !worseHits.empty() )
    {
        SPAN wide = aSpan;

        for( double s : worseHits )
        {
            if( std::abs( s - ( aSpan.m_s0 + aSpan.m_s1 ) / 2.0 ) < DetourReach() )
            {
                wide.m_s0 = std::min( wide.m_s0, s );
                wide.m_s1 = std::max( wide.m_s1, s );
            }
        }

        if( wide.m_s0 < aSpan.m_s0 - S_EPSILON || wide.m_s1 > aSpan.m_s1 + S_EPSILON )
            return deflect( aSpine, wide, aLo, true );
    }

    return false;
}


bool BRAID_BUNDLE::blockedBoth( const PATH& aPath, double aS0, double aS1, double aShift )
{
    const double coarse = std::max( m_step, PROBE_CELL_PITCHES * m_pitch );

    aS0 = std::max( 0.0, aS0 );
    aS1 = std::min( aPath.Length(), aS1 );

    // Cells cut at the path's vertices and at fixed steps along each segment's line, as
    // probeObstacles cuts them
    std::vector<double> cuts = { aS0, aS1 };
    std::vector<double> line;

    for( size_t j = 0; j + 1 < aPath.m_cum.size(); j++ )
    {
        if( aPath.m_cum[j + 1] <= aS0 || aPath.m_cum[j] >= aS1 )
            continue;

        if( aPath.m_cum[j] > aS0 )
            cuts.push_back( aPath.m_cum[j] );

        line.clear();
        lineBounds( aPath.m_pts[j], aPath.m_tangent[j], aPath.m_cum[j + 1] - aPath.m_cum[j],
                    coarse, line );

        for( double d : line )
        {
            if( aPath.m_cum[j] + d > aS0 && aPath.m_cum[j] + d < aS1 )
                cuts.push_back( aPath.m_cum[j] + d );
        }
    }

    std::sort( cuts.begin(), cuts.end() );

    // Cell by cell, as probeObstacles does: blocked on both layers within one cell.  Every
    // lane and half lane, every copper, as in the body.
    for( size_t c = 0; c + 1 < cuts.size(); c++ )
    {
        if( cuts[c + 1] - cuts[c] < S_EPSILON )
            continue;

        bool front = false;
        bool back = false;

        // Every lane and half lane, as in the body; on an arc the lanes only (as there)
        const int every =
                onArc( aPath.m_cum, aPath.m_onArc, ( cuts[c] + cuts[c + 1] ) / 2.0 ) ? 2 : 1;

        for( int half = 0; half <= 2 * ( m_lanes - 1 ); half += every )
        {
            const SEG seg( toGrid( aPath.PointAt( cuts[c], offsetOf( half / 2.0, cuts[c] ) + aShift ) ),
                           toGrid( aPath.PointAt( cuts[c + 1],
                                                  offsetOf( half / 2.0, cuts[c + 1] ) + aShift ) ) );

            if( !front )
            {
                m_probes++;
                front = m_params.m_trackBlocked( seg, m_params.m_frontLayer, -1 )
                        || sidePadBlocked( seg, m_params.m_frontLayer, -1 );
            }

            if( !back )
            {
                m_probes++;
                back = m_params.m_trackBlocked( seg, m_params.m_backLayer, -1 )
                       || sidePadBlocked( seg, m_params.m_backLayer, -1 );
            }

            if( front && back )
                return true;
        }
    }

    return false;
}


double BRAID_BUNDLE::frontBlocked( const PATH& aPath, double aS0, double aS1,
                                   std::vector<SPAN>* aSpans, double aShift )
{
    const double coarse = std::max( m_step, PROBE_CELL_PITCHES * m_pitch );

    aS0 = std::max( 0.0, aS0 );
    aS1 = std::min( aPath.Length(), aS1 );

    if( !m_params.m_trackBlocked || aS1 <= aS0 )
        return 0.0;

    std::vector<double> cuts = { aS0, aS1 };
    std::vector<double> line;

    for( size_t j = 0; j + 1 < aPath.m_cum.size(); j++ )
    {
        if( aPath.m_cum[j + 1] <= aS0 || aPath.m_cum[j] >= aS1 )
            continue;

        if( aPath.m_cum[j] > aS0 )
            cuts.push_back( aPath.m_cum[j] );

        line.clear();
        lineBounds( aPath.m_pts[j], aPath.m_tangent[j], aPath.m_cum[j + 1] - aPath.m_cum[j],
                    coarse, line );

        for( double d : line )
        {
            if( aPath.m_cum[j] + d > aS0 && aPath.m_cum[j] + d < aS1 )
                cuts.push_back( aPath.m_cum[j] + d );
        }
    }

    std::sort( cuts.begin(), cuts.end() );

    double total = 0.0;

    for( size_t c = 0; c + 1 < cuts.size(); c++ )
    {
        if( cuts[c + 1] - cuts[c] < S_EPSILON )
            continue;

        const int every =
                onArc( aPath.m_cum, aPath.m_onArc, ( cuts[c] + cuts[c + 1] ) / 2.0 ) ? 2 : 1;

        for( int half = 0; half <= 2 * ( m_lanes - 1 ); half += every )
        {
            const SEG seg( toGrid( aPath.PointAt( cuts[c], offsetOf( half / 2.0, cuts[c] ) + aShift ) ),
                           toGrid( aPath.PointAt( cuts[c + 1],
                                                  offsetOf( half / 2.0, cuts[c + 1] ) + aShift ) ) );

            m_probes++;

            if( m_params.m_trackBlocked( seg, m_params.m_frontLayer, -1 )
                || sidePadBlocked( seg, m_params.m_frontLayer, -1 ) )
            {
                total += cuts[c + 1] - cuts[c];

                if( aSpans )
                    aSpans->push_back( { cuts[c], cuts[c + 1] } );

                break;
            }
        }
    }

    return total;
}


void BRAID_BUNDLE::probeObstacles()
{
    PHASE_TIMER timer( PH_PROBE_CELLS );

    m_blockedFront.clear();
    m_blockedBack.clear();

    if( !m_params.m_trackBlocked )
        return;

    // Cell bounds: every vertex of the rounded spine, so each cell lies on one straight segment
    // and its probes are exact chords of the lanes; the runway ends, where the probes change
    // from per-net to every-copper; and a coarse step in between, cut at fixed steps along
    // each segment's line so an unmoved stretch probes the same cells as last time.  The
    // probes run along the lanes, so a coarse cell cannot miss anything; the bisection only
    // sharpens the ends.
    const double coarse = std::max( m_step, PROBE_CELL_PITCHES * m_pitch );
    std::vector<double> bounds = m_sp.m_cum;
    std::vector<double> cuts;

    bounds.push_back( std::clamp( m_runway, 0.0, m_length ) );
    bounds.push_back( std::clamp( m_length - m_runway, 0.0, m_length ) );

    // A ramp's cells are the copper's chords there
    for( double s : rampSamples() )
    {
        if( s > 0.0 && s < m_length )
            bounds.push_back( s );
    }

    for( size_t j = 0; j + 1 < m_sp.m_cum.size(); j++ )
    {
        cuts.clear();
        lineBounds( m_sp.m_pts[j], m_sp.m_tangent[j], m_sp.m_cum[j + 1] - m_sp.m_cum[j], coarse, cuts );

        for( double d : cuts )
            bounds.push_back( m_sp.m_cum[j] + d );
    }

    std::sort( bounds.begin(), bounds.end() );

    std::vector<double> cells;

    for( double b : bounds )
    {
        if( cells.empty() || b - cells.back() > S_EPSILON )
            cells.push_back( b );
    }

    for( int layer : { m_params.m_frontLayer, m_params.m_backLayer } )
    {
        std::vector<SPAN>& out = ( layer == m_params.m_backLayer ) ? m_blockedBack
                                                                     : m_blockedFront;

        auto mark =
                [&]( double aA, double aB )
                {
                    if( !out.empty() && aA - out.back().m_s1 < S_EPSILON )
                        out.back().m_s1 = aB;
                    else
                        out.push_back( { aA, aB } );
                };

        std::function<bool( double, double )> refine =
                [&]( double aA, double aB ) -> bool
                {
                    if( !cellBlocked( aA, aB, layer ) )
                        return false;

                    if( aB - aA <= m_step )
                    {
                        mark( aA, aB );
                        return true;
                    }

                    double mid = ( aA + aB ) / 2.0;
                    bool   hit = refine( aA, mid );

                    hit |= refine( mid, aB );

                    // Rounding the halves to the grid can lose a grazing hit: keep the whole cell
                    if( !hit )
                        mark( aA, aB );

                    return true;
                };

        for( size_t i = 0; i + 1 < cells.size(); i++ )
            refine( cells[i], cells[i + 1] );
    }
}


bool BRAID_BUNDLE::cellBlocked( double aA, double aB, int aLayer )
{
    // Along the lane from its offset at the cell's start to its offset at the cell's end: on a
    // ramp the cells are the copper's own chords
    auto probe =
            [&]( double aLane, int aNet )
            {
                const SEG seg( PointAt( aA, offsetOf( aLane, aA ) ),
                               PointAt( aB, offsetOf( aLane, aB ) ) );

                m_probes++;
                return m_params.m_trackBlocked( seg, aLayer, aNet )
                       || sidePadBlocked( seg, aLayer, aNet );
            };

    // In the runways the lanes hold still and each carries a known net
    const std::vector<int>* riders = nullptr;

    if( aB <= m_runway + S_EPSILON )
        riders = &m_plan->StartOrder();
    else if( aA >= m_length - m_runway - S_EPSILON )
        riders = &m_plan->Orders().back();

    if( riders )
    {
        for( int lane = 0; lane < m_lanes; lane++ )
        {
            // A net gone along the way leaves its lane empty (peel-offs)
            if( !presentAt( ( *riders )[lane], aA ) )
                continue;

            if( probe( lane, ( *riders )[lane] ) )
                return true;
        }

        return false;
    }

    // In the body any net may ride any lane, and lanes move inside stage windows: every lane
    // and half lane, every copper.  On a ramp no lane moves across, nor on a corner's arc (the
    // windows stand on straights only): the lanes only.  Where nets have left (peel-offs), the
    // lanes of those still in the bundle.
    const double mid = ( aA + aB ) / 2.0;
    const int    every = ( inRamp( mid ) || onArc( m_sp.m_cum, m_sp.m_onArc, mid ) ) ? 2 : 1;
    int          first = 0;
    int          last = 2 * ( m_lanes - 1 );

    if( !m_probeGone.empty() )
    {
        double lo = 0.0;
        double hi = 0.0;

        if( !probeLanes( aA, aB, lo, hi ) )
            return false;

        first = std::max( first, (int) std::floor( lo + S_EPSILON ) * 2 );
        last = std::min( last, (int) std::ceil( 2.0 * hi - S_EPSILON ) );

        if( every == 1 )
            first = std::max( 0, (int) std::floor( 2.0 * lo + S_EPSILON ) );
    }

    for( int half = first; half <= last; half += every )
    {
        if( probe( half / 2.0, -1 ) )
            return true;
    }

    return false;
}


bool BRAID_BUNDLE::sidePadBlocked( const SEG& aSeg, int aLayer, int aNet ) const
{
    // The world's probes let the bundle's own pads through: the body stops short of the end
    // pads, but a pad beside the spine, where a net leaves along the way, is in the body's way
    // like any other copper but its own net's
    const double gap = m_params.m_trackWidth / 2.0 + m_params.m_clearance;

    for( const PAD_END& pad : m_sidePads )
    {
        const bool on = aLayer == m_params.m_frontLayer ? pad.m_onFront : pad.m_onBack;

        if( on && pad.m_net != aNet && BRAID_FAN::PadDistance( pad, aSeg ) < gap )
            return true;
    }

    return false;
}


bool BRAID_BUNDLE::presentAt( int aNet, double aS ) const
{
    auto it = m_probeGone.find( aNet );

    return it == m_probeGone.end() || aS < it->second - S_EPSILON;
}


bool BRAID_BUNDLE::probeLanes( double aA, double aB, double& aLo, double& aHi ) const
{
    aLo = 0.0;
    aHi = m_lanes - 1.0;

    if( m_probeGone.empty() || !m_plan )
        return m_lanes > 0;

    bool any = false;

    for( int net : m_plan->StartOrder() )
    {
        if( !presentAt( net, aA ) )
            continue;

        for( double s : { aA, aB } )
        {
            const double lane = laneAt( net, s );

            aLo = any ? std::min( aLo, lane ) : lane;
            aHi = any ? std::max( aHi, lane ) : lane;
            any = true;
        }
    }

    return any;
}


bool BRAID_BUNDLE::viaSpotOk( double aS, const std::vector<std::pair<double, int>>& aLanes ) const
{
    if( !m_params.m_viaBlocked )
        return true;

    for( const auto& [offset, net] : aLanes )
    {
        m_probes++;

        const VECTOR2I at = PointAt( aS, offset );

        if( m_params.m_viaBlocked( at, net ) )
            return false;

        // The pads of the nets leaving along the way, which the probes are not shown (they
        // are the bundle's own)
        for( const PAD_END& pad : m_sidePads )
        {
            if( pad.m_net != net
                && BRAID_FAN::PadDistance( pad, SEG( at, at ) )
                           < m_params.m_viaDiameter / 2.0 + m_params.m_clearance )
            {
                return false;
            }
        }
    }

    return true;
}


void BRAID_BUNDLE::findUnderpasses()
{
    PHASE_TIMER timer( PH_UNDERPASSES );

    m_underpasses.clear();

    // A via reaches further than a lane-width track: start looking for its spot this far out
    const double margin = std::max( 0.0, ( m_params.m_viaDiameter - m_params.m_trackWidth ) / 2.0 );
    std::vector<std::pair<double, int>> lanes;

    for( int lane = 0; lane < m_lanes; lane++ )
        lanes.emplace_back( spreadOffsetOf( lane ), -1 );

    // Where nets have left (peel-offs), the vias of the lanes still in the bundle
    auto lanesAt =
            [&]( double aS ) -> std::vector<std::pair<double, int>>
            {
                if( m_probeGone.empty() )
                    return lanes;

                std::vector<std::pair<double, int>> present;
                double                              lo = 0.0;
                double                              hi = 0.0;

                if( !probeLanes( aS, aS, lo, hi ) )
                    return present;

                for( int lane = 0; lane < m_lanes; lane++ )
                {
                    if( lane >= std::floor( lo + S_EPSILON ) && lane <= std::ceil( hi - S_EPSILON ) )
                        present.emplace_back( spreadOffsetOf( lane ), -1 );
                }

                return present;
            };

    // Walk from aFrom in aDir to the first spot where every lane's via is clear.  It must not
    // be blocked on either layer, and the run to it is on the back layer, so the walk gives up
    // at back-layer copper.
    auto search =
            [&]( double aFrom, double aDir, double& aSpot )
            {
                for( double s = aFrom; s > 0.0 && s < m_length; s += aDir * m_step )
                {
                    if( overlaps( m_blockedBack, s, s ) )
                        return false;

                    if( overlaps( m_blockedFront, s, s ) )
                        continue;

                    if( viaSpotOk( s, lanesAt( s ) ) )
                    {
                        aSpot = s;
                        return true;
                    }
                }

                return false;
            };

    for( const SPAN& front : m_blockedFront )
    {
        // Already inside the underpass before
        if( !m_underpasses.empty() && front.m_s1 <= m_underpasses.back().m_s1 )
            continue;

        bool both = false;

        for( const SPAN& back : m_blockedBack )
        {
            double a = std::max( front.m_s0, back.m_s0 );
            double b = std::min( front.m_s1, back.m_s1 );

            if( a <= b )
            {
                addProblem( PROBLEM_KIND::BLOCKED_BOTH, a, b );
                both = true;
            }
        }

        if( both )
            continue;

        double dive = 0.0;
        double surface = 0.0;

        if( !search( front.m_s0 - margin, -1.0, dive )
            || !search( front.m_s1 + margin, 1.0, surface ) )
        {
            addProblem( PROBLEM_KIND::NO_VIA_SPOT, front.m_s0, front.m_s1 );
            continue;
        }

        if( !m_underpasses.empty() && dive < m_underpasses.back().m_s1 + m_pitch
            && !overlaps( m_blockedBack, m_underpasses.back().m_s1, dive ) )
        {
            m_underpasses.back().m_s1 = std::max( m_underpasses.back().m_s1, surface );
        }
        else
        {
            m_underpasses.push_back( { dive, surface } );
        }
    }

    // The user's layer change (PARAMS::m_layerChange): from there on every net runs on the
    // other layer, to its end pads, as an underpass that does not surface; it starts a runway
    // from either end of the body at the least
    if( m_params.m_layerChange && m_length > 2.0 * m_runway )
    {
        const double at = std::clamp( *m_params.m_layerChange, m_runway, m_length - m_runway );

        m_underpasses.erase( std::remove_if( m_underpasses.begin(), m_underpasses.end(),
                                             [&]( const SPAN& aSpan )
                                             {
                                                 return aSpan.m_s1 > at;
                                             } ),
                             m_underpasses.end() );

        m_underpasses.push_back( { at, m_length } );
    }
}


std::vector<double> BRAID_BUNDLE::windowMotion( double aSlope ) const
{
    const double pitch = m_pitch;
    const double spacing = m_params.m_trackWidth + m_params.m_clearance;

    // Two lanes a pitch apart, both sloped at most m, stay pitch / sqrt( 1 + m^2 ) apart.  Keep
    // that above track width plus clearance, with a tenth to spare.  Smoothstep's steepest
    // slope is 1.5 times the average, so the motion length follows from the largest shift.
    double ratio = pitch / std::max( 1.0, spacing );
    double slope = std::clamp( aSlope, 0.01, 0.9 ) * std::sqrt( std::max( 1e-6, ratio * ratio - 1.0 ) );

    std::vector<double> motion;

    for( int k = 0; k < m_plan->StageCount(); k++ )
    {
        int shift = 0;

        for( int net : m_plan->StartOrder() )
            shift = std::max( shift, std::abs( m_plan->LaneAt( net, k + 1 )
                                               - m_plan->LaneAt( net, k ) ) );

        motion.push_back( std::max( pitch, 1.5 * shift * pitch / slope ) );
    }

    return motion;
}


void BRAID_BUNDLE::layoutWindows()
{
    PHASE_TIMER timer( PH_WINDOWS );

    m_windows.clear();
    m_baseWindows.clear();
    m_nudgeNotes.clear();
    m_overrun = 0.0;
    m_crossingUsed = std::clamp( m_params.m_crossingSlope, 0.01, 0.9 );

    const int stages = m_plan->StageCount();

    if( stages == 0 )
        return;

    const double pitch = m_pitch;
    const double begin = windowsBegin();
    const double end = windowsEnd();
    const double gap = pitch;
    const double asked = std::clamp( m_params.m_crossingSlope, 0.01, 0.9 );

    // Right before an underpass first, so diving groups stay down through it; then plain
    // first fit.  The user's nudges go from there; a request with no legal answer at all
    // leaves the windows where the layout put them.
    // On the straights first, as the stages always stood where those have room; where they
    // have not, on corners too: a stage need not wait for a straight long enough for it
    auto fits =
            [&]( const std::vector<double>& aMotion )
            {
                for( bool corners : { false, true } )
                {
                    m_windowsOnCorners = corners;

                    if( placeWindows( aMotion, true )
                        || ( !m_underpasses.empty() && placeWindows( aMotion, false ) ) )
                    {
                        return true;
                    }
                }

                return false;
            };

    // The crossings as gentle as asked where the spine has room for them; where it has not,
    // steeper, up to the steepest the spacing allows, before the stages are squeezed or the
    // body runs past the spine's end: a gentle crossing is a preference, the spine is the
    // user's drawing
    std::vector<double> slopes = { asked };

    for( double f : { 0.25, 0.5, 0.75, 1.0 } )
    {
        if( asked < 0.9 - 1e-9 )
            slopes.push_back( asked + f * ( 0.9 - asked ) );
    }

    m_crossingUsed = asked;

    std::vector<double> motion = windowMotion( asked );
    bool                laid = false;

    for( double slope : slopes )
    {
        std::vector<double> trial = windowMotion( slope );

        if( fits( trial ) )
        {
            motion = std::move( trial );
            m_crossingUsed = slope;
            laid = true;
            break;
        }
    }

    if( laid )
    {
        m_baseWindows = m_windows;

        bool nudged = false;

        for( double nudge : m_params.m_stageNudges )
            nudged |= nudge != 0.0;

        if( nudged && !nudgeWindows() )
            m_windows = m_baseWindows;

        return;
    }

    bool nudged = false;

    for( double nudge : m_params.m_stageNudges )
        nudged |= nudge != 0.0;

    // Not clear of the obstacles: on the spine regardless of what is blocked there, each
    // window standing on something reported.  The lanes keep their spacing; what they run
    // through is reported, and the placer will not commit it.  As gentle as asked when that
    // fits so, else the steepest.
    m_ignoreObstacles = true;

    bool placed = fits( motion );

    if( !placed && slopes.size() > 1 )
    {
        motion = windowMotion( slopes.back() );
        m_crossingUsed = slopes.back();
        placed = fits( motion );
    }

    m_ignoreObstacles = false;

    if( placed )
    {
        bool reported = false;

        // (hero finding 1) Windows on what is blocked still take their nudges, as far as the
        // straights allow: a clear spot near the one asked for when there is one, else the
        // spot itself regardless; the windows not clear are reported below
        m_baseWindows = m_windows;

        if( nudged && !nudgeWindows( true ) )
            m_windows = m_baseWindows;

        for( const WINDOW& w : m_windows )
        {
            if( windowFrom( w.m_stage, w.m_s0, windowLength( w.m_s0, w.m_s1 ) ) != w.m_s0 )
            {
                addProblem( PROBLEM_KIND::SQUEEZED, w.m_s0, w.m_s1 );
                reported = true;
            }
        }

        if( !reported )
            addProblem( PROBLEM_KIND::SQUEEZED, begin, std::max( begin, end ) );

        return;
    }

    // Not even the straights have room: the body must run on past the spine's end, along its
    // last straight, until every window fits on it back to back past the underpasses there
    double from = m_length;

    if( !m_straights.empty() && m_straights.back().m_s1 >= m_length - S_EPSILON )
        from = m_straights.back().m_s0;

    from = std::max( from, begin );

    double need = 0.0;

    for( double m : motion )
        need += 2.0 * m_lead + m + gap;

    for( const SPAN& under : m_underpasses )
    {
        if( under.m_s1 > from )
            need += under.m_s1 - std::max( under.m_s0, from ) + 2.0 * gap;
    }

    m_overrun = std::max( 0.0, from + need - end ) + pitch;

    // Until then, back to back over the whole body, the motion squeezed: spacing is not
    // promised here, which is why the caller runs the body on and lays them out again
    addProblem( PROBLEM_KIND::SQUEEZED, begin, std::max( begin, end ) );
    m_windows.clear();

    double total = 0.0;

    for( double m : motion )
        total += m;

    double room = end - begin - stages * 2.0 * m_lead - ( stages - 1 ) * gap;
    double squeeze = room > 0.0 ? std::min( 1.0, room / total ) : 0.0;

    double cursor = begin;

    for( int k = 0; k < stages; k++ )
    {
        double length = 2.0 * m_lead + std::max( motion[k] * squeeze, 0.25 * pitch );
        m_windows.push_back( { k, cursor, windowEnd( cursor, length ) } );
        cursor = m_windows.back().m_s1 + gap;
    }

    m_baseWindows = m_windows;

    // Squeezed back to back over the whole body: nothing to nudge
    for( int k = 0; nudged && k < stages; k++ )
    {
        const double nudge = k < (int) m_params.m_stageNudges.size() ? m_params.m_stageNudges[k]
                                                                      : 0.0;

        if( nudge != 0.0 )
        {
            m_nudgeNotes.push_back( { k, nudge, 0.0, NUDGE_STOP::NO_ROOM,
                                      m_windows[k].m_s0 + nudge, true } );
        }
    }
}


bool BRAID_BUNDLE::nudgeWindows( bool aLoose )
{
    const std::vector<WINDOW>& base = m_baseWindows;
    const int                  stages = (int) base.size();
    const double               gap = m_pitch;
    const double               end = windowsEnd();

    auto nudgeOf =
            [&]( int aStage )
            {
                return aStage < (int) m_params.m_stageNudges.size()
                               ? m_params.m_stageNudges[aStage] : 0.0;
            };

    // The legal window start in [aLo, aHi] nearest aTarget: the asked-for spot itself when
    // legal, else outward a step at a time, the asked-for direction first on a tie
    auto nearest =
            [&]( int aStage, double aTarget, double aLength, double aLo, double aHi )
            {
                const double from = std::clamp( aTarget, aLo, aHi );
                const double dir = aTarget >= from ? 1.0 : -1.0;

                if( windowFrom( aStage, from, aLength ) == from )
                    return from;

                for( double d = m_step; from - d >= aLo - S_EPSILON || from + d <= aHi + S_EPSILON;
                     d += m_step )
                {
                    for( double s : { from + dir * d, from - dir * d } )
                    {
                        if( s < aLo - S_EPSILON || s > aHi + S_EPSILON )
                            continue;

                        s = std::clamp( s, aLo, aHi );

                        if( windowFrom( aStage, s, aLength ) == s )
                            return s;
                    }
                }

                return -1.0;
            };

    // Room the stages after each one need at the least, packed back to back
    std::vector<double> after( stages + 1, 0.0 );

    for( int k = stages - 1; k >= 0; k-- )
        after[k] = after[k + 1] + windowLength( base[k].m_s0, base[k].m_s1 ) + gap;

    std::vector<WINDOW>     placed;
    std::vector<NUDGE_NOTE> notes;
    double                  cursor = windowsBegin();

    // Every stage nudged gets a note: where it landed, and what stopped it short
    auto dropped =
            [&]()
            {
                m_nudgeNotes.clear();

                for( int k = 0; k < stages; k++ )
                {
                    if( nudgeOf( k ) != 0.0 )
                    {
                        m_nudgeNotes.push_back( { k, nudgeOf( k ), 0.0, NUDGE_STOP::NO_ROOM,
                                                  base[k].m_s0 + nudgeOf( k ), false } );
                    }
                }

                return false;
            };

    for( int k = 0; k < stages; k++ )
    {
        // (lengths in rampU()'s measure: a window may stand on corners)
        const double length = windowLength( base[k].m_s0, base[k].m_s1 );
        const double target = base[k].m_s0 + nudgeOf( k );
        const double lo = cursor;
        const double hi = rampS( rampU( end ) - after[k + 1] - length );

        // A window stops at the next one's spot rather than shove it along; only when there
        // is no legal spot short of it does it go past and the next one give way
        double stop = hi;

        if( k + 1 < stages )
            stop = std::min( hi, rampS( rampU( base[k + 1].m_s0 + nudgeOf( k + 1 ) - gap ) - length ) );

        double at = -1.0;
        bool   squeezed = false;

        // Loose (the windows on what is blocked already): a clear spot only near the one asked
        // for, then the spot itself on a straight regardless
        const double reach = aLoose ? std::max( std::abs( nudgeOf( k ) ), length )
                                    : std::numeric_limits<double>::infinity();
        const double nearLo = std::max( lo, target - reach );

        if( stop >= nearLo )
            at = nearest( k, target, length, nearLo, std::min( stop, target + reach ) );

        if( at < 0.0 && hi > stop && hi >= lo )
        {
            const double from = std::max( lo, stop );

            if( std::min( hi, target + reach ) >= from )
                at = nearest( k, target, length, from, std::min( hi, target + reach ) );
        }

        if( at < 0.0 && aLoose )
        {
            m_ignoreObstacles = true;

            if( stop >= lo )
                at = nearest( k, target, length, lo, stop );

            if( at < 0.0 && hi > stop && hi >= lo )
                at = nearest( k, target, length, std::max( lo, stop ), hi );

            m_ignoreObstacles = false;
            squeezed = at >= 0.0;
        }

        if( at < 0.0 )
            return dropped();

        placed.push_back( { k, at, windowEnd( at, length ) } );
        cursor = placed.back().m_s1 + gap;

        if( nudgeOf( k ) == 0.0 )
            continue;

        NUDGE_NOTE note{ k, nudgeOf( k ), at - base[k].m_s0, NUDGE_STOP::NONE, target, squeezed };

        if( std::abs( at - target ) > m_step )
        {
            // What is at the spot asked for: the body's ends, a neighbour, else the first rule
            // the window breaks there
            // (past them, what is at the last spot inside, when it lands further off)
            const double inside = std::clamp( target, lo, std::max( lo, hi ) );

            if( target > stop + S_EPSILON && at <= stop + S_EPSILON && target <= hi + S_EPSILON )
                note.m_stop = NUDGE_STOP::NEIGHBOUR;
            else if( std::abs( at - inside ) > 2.0 * m_step )
                windowFrom( k, inside, length, &note.m_stop );

            if( note.m_stop == NUDGE_STOP::NONE )
            {
                if( target < lo - S_EPSILON )
                    note.m_stop = k == 0 ? NUDGE_STOP::BODY_START : NUDGE_STOP::NEIGHBOUR;
                else if( target > hi + S_EPSILON )
                    note.m_stop = k + 1 == stages ? NUDGE_STOP::BODY_END : NUDGE_STOP::NEIGHBOUR;
                else if( target > stop + S_EPSILON && at <= stop + S_EPSILON )
                    note.m_stop = NUDGE_STOP::NEIGHBOUR;
            }

            if( note.m_stop == NUDGE_STOP::NONE )
                note.m_stop = NUDGE_STOP::NEIGHBOUR;
        }

        notes.push_back( note );
    }

    m_windows = std::move( placed );
    m_nudgeNotes = std::move( notes );
    return true;
}


const char* BRAID_BUNDLE::NudgeStopWords( NUDGE_STOP aStop )
{
    switch( aStop )
    {
    case NUDGE_STOP::NONE:       return "";
    case NUDGE_STOP::BODY_START: return "the body's start (the stages keep a runway and their "
                                        "spread's ramp from it)";
    case NUDGE_STOP::BODY_END:   return "the body's end (the stages keep a runway and their "
                                        "spread's ramp from it)";
    case NUDGE_STOP::NEIGHBOUR:  return "a neighbouring stage (stages keep their order and a gap)";
    case NUDGE_STOP::CORNER:     return "a bend in the spine (a stage stands on one straight)";
    case NUDGE_STOP::BLOCKED:    return "copper in the way there";
    case NUDGE_STOP::UNDERPASS:  return "an underpass there";
    case NUDGE_STOP::SPREAD:     return "no room there for the lanes to spread for its vias";
    case NUDGE_STOP::VIA_SPOT:   return "no clear spot for its vias there";
    case NUDGE_STOP::NO_ROOM:    return "no legal spot for every stage at once, so the nudges "
                                        "were dropped";
    }

    return "";
}


double BRAID_BUNDLE::windowFrom( int aStage, double aS0, double aLength, NUDGE_STOP* aWhy ) const
{
    auto why =
            [&]( NUDGE_STOP aStop )
            {
                if( aWhy && *aWhy == NUDGE_STOP::NONE )
                    *aWhy = aStop;
            };

    const double never = std::numeric_limits<double>::max();
    const double s1 = windowEnd( aS0, aLength );
    const double gap = m_pitch;

    // On one straight, or the next straight's start, while the layout tries the straights
    // first (where they have room, the stages stand there as they always did)
    if( !m_windowsOnCorners )
    {
        bool onStraight = false;

        for( const SPAN& straight : m_straights )
        {
            if( straight.m_s0 <= aS0 + S_EPSILON && aS0 < straight.m_s1 )
            {
                onStraight = s1 <= straight.m_s1 + S_EPSILON;
                break;
            }
        }

        if( !onStraight )
        {
            why( NUDGE_STOP::CORNER );

            for( const SPAN& straight : m_straights )
            {
                if( straight.m_s0 > aS0 + S_EPSILON )
                    return straight.m_s0;
            }

            return never;
        }
    }

    // Else anywhere on the spine, straights and corners alike (its length in rampU()'s
    // measure, so a corner's inside lane crosses no steeper than on a straight); only a corner
    // left as chords (miters, no one radius) it does not stand on: past it
    if( !std::isfinite( s1 ) || s1 > m_length + S_EPSILON )
    {
        why( NUDGE_STOP::CORNER );
        return never;
    }

    if( m_windowsOnCorners )
    {
        double pastBarrier = aS0;

        for( const SPAN& barrier : m_rampBarriers )
        {
            if( barrier.m_s0 < s1 && barrier.m_s1 > aS0 )
                pastBarrier = std::max( pastBarrier, barrier.m_s1 + m_step );
        }

        if( pastBarrier > aS0 )
        {
            why( NUDGE_STOP::CORNER );
            return pastBarrier;
        }
    }

    // Clear of everything blocked on either layer (unless told to stand on it regardless),
    // and a gap clear of the underpasses
    double past = aS0;

    for( const std::vector<SPAN>* spans : { &m_blockedFront, &m_blockedBack } )
    {
        for( const SPAN& span : *spans )
        {
            if( !m_ignoreObstacles && span.m_s0 <= s1 && span.m_s1 >= aS0 )
            {
                past = std::max( past, span.m_s1 + m_step );
                why( NUDGE_STOP::BLOCKED );
            }
        }
    }

    for( const SPAN& under : m_underpasses )
    {
        if( under.m_s0 - gap < s1 && under.m_s1 + gap > aS0 )
        {
            past = std::max( past, under.m_s1 + gap );
            why( NUDGE_STOP::UNDERPASS );
        }
    }

    // Its spread opens and closes on straights inside the body, and, ramps and all, keeps clear
    // of what a spread found blocked before
    if( !m_ignoreObstacles && !m_uniform && m_pitch != m_tight )
    {
        const double slack = m_viaReach + 2.0 * m_step;
        const double in = rampIn( rampBefore( aS0 - slack ) );
        const double out = rampOut( rampAfter( s1 + slack ) );

        if( !std::isfinite( out ) && !m_params.m_spreadEnds[1] )
        {
            why( NUDGE_STOP::SPREAD );
            return never;
        }

        if( !std::isfinite( in ) && !m_params.m_spreadEnds[0] )
        {
            past = std::max( past, aS0 + m_step );
            why( NUDGE_STOP::SPREAD );
        }

        for( const SPAN& span : m_spreadBlocked )
        {
            // Past it; or, when only a ramp pushed back past a corner reaches it, a step on
            if( span.m_s0 < out && span.m_s1 > in )
            {
                past = std::max( { past, span.m_s1 + m_viaReach + m_ramp, aS0 + m_step } );
                why( NUDGE_STOP::SPREAD );
            }
        }
    }

    if( past > aS0 )
        return past;

    // The diving group's vias at both ends
    std::vector<std::pair<double, int>> before;
    std::vector<std::pair<double, int>> after;

    for( int net : m_plan->StageNets( aStage ) )
    {
        before.emplace_back( spreadOffsetOf( m_plan->LaneAt( net, aStage ) ), net );
        after.emplace_back( spreadOffsetOf( m_plan->LaneAt( net, aStage + 1 ) ), net );
    }

    if( !m_ignoreObstacles && ( !viaSpotOk( aS0, before ) || !viaSpotOk( s1, after ) ) )
    {
        why( NUDGE_STOP::VIA_SPOT );
        return aS0 + m_step;
    }

    return aS0;
}


double BRAID_BUNDLE::windowEnd( double aS0, double aLength ) const
{
    if( !std::isfinite( aS0 ) )
        return aS0;

    return rampS( rampU( aS0 ) + aLength );
}


bool BRAID_BUNDLE::placeWindows( const std::vector<double>& aMotion, bool aBeforeUnderpasses )
{
    m_windows.clear();

    const double end = windowsEnd();
    const double gap = m_pitch;
    const double slide = ( MERGE_PITCHES - 1.0 ) * m_pitch;
    double       cursor = windowsBegin();

    for( int k = 0; k < (int) aMotion.size(); k++ )
    {
        const double length = 2.0 * m_lead + aMotion[k];
        double       at = -1.0;

        if( aBeforeUnderpasses )
        {
            // The first underpass with room before it: end the window a gap short of it, or
            // a little earlier, close enough that the diving group's stretches merge
            for( const SPAN& under : m_underpasses )
            {
                double s0 = rampS( rampU( under.m_s0 - gap ) - length );

                if( s0 < cursor )
                    continue;

                for( double s = s0; s >= cursor && s >= s0 - slide && at < 0.0; s -= m_step )
                {
                    if( windowFrom( k, s, length ) == s )
                        at = s;
                }

                break;
            }
        }

        for( double s = cursor; at < 0.0 && windowEnd( s, length ) <= end; )
        {
            double next = windowFrom( k, s, length );

            if( next == s )
                at = s;
            else
                s = next;
        }

        if( at < 0.0 )
            return false;

        m_windows.push_back( { k, at, windowEnd( at, length ) } );
        cursor = m_windows.back().m_s1 + gap;
    }

    return true;
}


std::vector<BRAID_BUNDLE::SPAN> BRAID_BUNDLE::backSpansOf( int aNet ) const
{
    std::vector<SPAN> mine;

    for( const WINDOW& w : m_windows )
    {
        const std::vector<int>& divers = m_plan->StageNets( w.m_stage );

        if( std::find( divers.begin(), divers.end(), aNet ) != divers.end() )
            mine.push_back( { w.m_s0, w.m_s1 } );
    }

    for( const SPAN& under : m_underpasses )
        mine.push_back( under );

    std::sort( mine.begin(), mine.end(),
               []( const SPAN& aA, const SPAN& aB )
               {
                   return aA.m_s0 < aB.m_s0;
               } );

    // Stretches that nearly touch merge, saving two vias, when the back layer is open between
    // them and no other stage moves its group through the gap
    std::vector<SPAN> merged;

    for( const SPAN& span : mine )
    {
        if( !merged.empty() )
        {
            SPAN&  last = merged.back();
            double a = last.m_s1;
            double b = span.m_s0;
            bool   join = b - a < MERGE_PITCHES * m_pitch && !overlaps( m_blockedBack, a, b );

            for( const WINDOW& w : m_windows )
            {
                if( w.m_s0 < b && w.m_s1 > a )
                    join = false;
            }

            if( join )
            {
                last.m_s1 = std::max( last.m_s1, span.m_s1 );
                continue;
            }
        }

        merged.push_back( span );
    }

    return merged;
}


VECTOR2I BRAID_BUNDLE::LanePoint( int aNet, double aS ) const
{
    if( !m_valid )
        return VECTOR2I();

    return toGrid( pointAt( aS, offsetOf( laneAt( aNet, aS ), aS ) ) );
}


bool BRAID_BUNDLE::DiveAt( int aNet, VECTOR2I& aPos, double& aS ) const
{
    if( !m_valid )
        return false;

    const RUN* run = RunOf( aNet );

    if( !run )
        return false;

    for( const WINDOW& w : m_windows )
    {
        const std::vector<int>& divers = m_plan->StageNets( w.m_stage );

        if( std::find( divers.begin(), divers.end(), aNet ) == divers.end() )
            continue;

        for( const SPAN& span : run->m_backSpans )
        {
            if( span.m_s0 <= w.m_s0 + S_EPSILON && w.m_s0 <= span.m_s1 + S_EPSILON )
            {
                aS = span.m_s0;
                aPos = LanePoint( aNet, span.m_s0 );
                return true;
            }
        }
    }

    return false;
}


double BRAID_BUNDLE::offsetOf( double aLane, double aS ) const
{
    return ( aLane - ( m_lanes - 1 ) / 2.0 ) * pitchAt( aS );
}


double BRAID_BUNDLE::spreadOffsetOf( double aLane ) const
{
    return ( aLane - ( m_lanes - 1 ) / 2.0 ) * m_pitch;
}


double BRAID_BUNDLE::pitchAt( double aS ) const
{
    const double delta = m_pitch - m_tight;

    for( const SPREAD& z : m_spreads )
    {
        if( aS >= z.m_s0 && aS <= z.m_s1 )
            return m_pitch;

        // (hero finding 4) Along the ramps' measure: on a straight the arclength itself
        if( aS > z.m_in && aS < z.m_s0 )
        {
            const double u = rampU( aS );
            const double u0 = rampU( z.m_in );
            return m_tight + delta * smoothstep( ( u - u0 ) / ( rampU( z.m_s0 ) - u0 ) );
        }

        if( aS > z.m_s1 && aS < z.m_out )
        {
            const double u = rampU( aS );
            const double u1 = rampU( z.m_out );
            return m_tight + delta * smoothstep( ( u1 - u ) / ( u1 - rampU( z.m_s1 ) ) );
        }
    }

    return m_tight;
}


bool BRAID_BUNDLE::inRamp( double aS ) const
{
    for( const SPREAD& z : m_spreads )
    {
        if( ( aS > z.m_in && aS < z.m_s0 ) || ( aS > z.m_s1 && aS < z.m_out ) )
            return true;
    }

    return false;
}


std::vector<double> BRAID_BUNDLE::rampSamples() const
{
    std::vector<double> out;

    if( m_spreads.empty() )
        return out;

    const std::vector<double> grid = rampGrid( ( m_lanes - 1 ) / 2.0 * ( m_pitch - m_tight ),
                                               m_params.m_fan.m_chordError );

    for( const SPREAD& z : m_spreads )
    {
        for( double u : grid )
        {
            if( std::isfinite( z.m_in ) )
            {
                const double a = rampU( z.m_in );
                out.push_back( rampS( a + u * ( rampU( z.m_s0 ) - a ) ) );
            }

            if( std::isfinite( z.m_out ) )
            {
                const double b = rampU( z.m_out );
                out.push_back( rampS( b - u * ( b - rampU( z.m_s1 ) ) ) );
            }
        }
    }

    return out;
}


double BRAID_BUNDLE::windowsBegin() const
{
    // Clear of the runway; with spreads, far enough in that a window's spread closes before
    // the body's start, so the fans meet tight lanes
    const double runway = m_runway + m_pitch;

    if( m_uniform )
        return runway;

    // (and the two steps a spread is rounded out by)
    return std::max( runway, m_viaReach + m_ramp + 2.0 * m_step );
}


double BRAID_BUNDLE::windowsEnd() const
{
    return m_length - windowsBegin();
}


double BRAID_BUNDLE::rampEndRoom() const
{
    // An offset lane's corner on the inside of a turn is its miter, that much short of the
    // spine's vertex: a ramp keeps that far from a straight's ends, so its samples stay in order
    return HalfWidth() * std::tan( ARC_STEP / 2.0 ) + m_step;
}


double BRAID_BUNDLE::rampBefore( double aS ) const
{
    // With arcs, lanes open anywhere: the latest spot at or before aS a ramp ends on, the ramp
    // over straights and corners alike (rampU()), its ends off a corner's arc (the lanes a
    // track pitch apart there have nanometres to spare, which a corner's arcs take, and a
    // ramp's end inside an arc fits its lanes no closer than the chord error) and no corner
    // left as chords inside it.  No straight is preferred: the spread opens right where
    // the vias need it, however the spine bends before them.
    if( m_params.m_fan.m_arcs && !m_sp.m_ucum.empty() )
    {
        for( double t = std::min( aS, m_length ); t >= -S_EPSILON; t -= m_step )
        {
            if( rampU( t ) - m_ramp < -S_EPSILON )
                break;

            const double in = rampIn( t );

            if( in >= -S_EPSILON && !onArcAt( in ) && !onArcAt( t )
                && !overlaps( m_rampBarriers, in, t ) )
            {
                return t;
            }
        }

        return -std::numeric_limits<double>::infinity();
    }

    // Without arcs: the latest spot at or before aS a ramp of m_ramp ends on, the ramp on one
    // straight
    const double room = rampEndRoom();
    double       best = -std::numeric_limits<double>::infinity();

    for( const SPAN& straight : m_straights )
    {
        const double a = straight.m_s0 > S_EPSILON ? straight.m_s0 + room : straight.m_s0;
        const double b = straight.m_s1 < m_length - S_EPSILON ? straight.m_s1 - room : straight.m_s1;
        const double t = std::min( b, aS );

        if( t - m_ramp >= a - S_EPSILON )
            best = std::max( best, t );
    }

    // (hero finding 4) With arcs a ramp may cross corners (rampU()): where no straight before aS
    // has room for it at all (a curling spine: the spread ran from the body's start), it ends
    // near aS when the spine before has room
    if( m_sp.m_ucum.empty() || std::isfinite( best ) )
        return best;

    // ... its tight end on a straight (the lanes a track pitch apart there have nanometres to
    // spare, which a corner's arcs take), so as late as that allows within a ramp of aS
    for( double t = std::min( aS, m_length ); t >= aS - m_ramp && t > best; t -= m_step )
    {
        const double in = rampIn( t );

        if( rampU( t ) - m_ramp >= -S_EPSILON && in >= -S_EPSILON && !onArcAt( in )
            && !overlaps( m_rampBarriers, in, t ) )
        {
            return t;
        }
    }

    return best;
}


double BRAID_BUNDLE::rampAfter( double aS ) const
{
    // As rampBefore(): with arcs the earliest spot at or after aS a ramp starts on, anywhere
    if( m_params.m_fan.m_arcs && !m_sp.m_ucum.empty() )
    {
        for( double t = std::max( aS, 0.0 ); t <= m_length + S_EPSILON; t += m_step )
        {
            if( rampU( m_length ) - rampU( t ) - m_ramp < -S_EPSILON )
                break;

            const double out = rampOut( t );

            if( out <= m_length + S_EPSILON && !onArcAt( out ) && !onArcAt( t )
                && !overlaps( m_rampBarriers, t, out ) )
            {
                return t;
            }
        }

        return std::numeric_limits<double>::infinity();
    }

    const double room = rampEndRoom();
    double       best = std::numeric_limits<double>::infinity();

    for( const SPAN& straight : m_straights )
    {
        const double a = straight.m_s0 > S_EPSILON ? straight.m_s0 + room : straight.m_s0;
        const double b = straight.m_s1 < m_length - S_EPSILON ? straight.m_s1 - room : straight.m_s1;
        const double t = std::max( a, aS );

        if( t + m_ramp <= b + S_EPSILON )
            best = std::min( best, t );
    }

    // (hero finding 4) As rampBefore(): across corners where no straight after aS has room
    if( m_sp.m_ucum.empty() || std::isfinite( best ) )
        return best;

    for( double t = std::max( aS, 0.0 ); t <= aS + m_ramp && t < best; t += m_step )
    {
        const double out = rampOut( t );

        if( rampU( m_length ) - rampU( t ) - m_ramp >= -S_EPSILON && out <= m_length + S_EPSILON
            && !onArcAt( out ) && !overlaps( m_rampBarriers, t, out ) )
        {
            return t;
        }
    }

    return best;
}


double BRAID_BUNDLE::rampU( double aS ) const
{
    const std::vector<double>& u = m_sp.m_ucum;
    const std::vector<double>& s = m_sp.m_us;

    if( u.empty() || u.size() != s.size() || !std::isfinite( aS ) )
        return aS;

    if( aS <= 0.0 )
        return aS;

    if( aS >= s.back() )
        return u.back() + ( aS - s.back() );

    const size_t j = std::upper_bound( s.begin(), s.end(), aS ) - s.begin() - 1;
    const double ds = s[j + 1] - s[j];

    return ds > 0.0 ? u[j] + ( u[j + 1] - u[j] ) * ( aS - s[j] ) / ds : u[j];
}


double BRAID_BUNDLE::rampS( double aU ) const
{
    const std::vector<double>& u = m_sp.m_ucum;
    const std::vector<double>& s = m_sp.m_us;

    if( u.empty() || u.size() != s.size() || !std::isfinite( aU ) )
        return aU;

    if( aU <= 0.0 )
        return aU;

    if( aU >= u.back() )
        return s.back() + ( aU - u.back() );

    const size_t j = std::upper_bound( u.begin(), u.end(), aU ) - u.begin() - 1;
    const double du = u[j + 1] - u[j];

    return du > 0.0 ? s[j] + ( s[j + 1] - s[j] ) * ( aU - u[j] ) / du : s[j];
}


bool BRAID_BUNDLE::onArcAt( double aS ) const
{
    return onArc( m_sp.m_cum, m_sp.m_onArc, aS );
}


double BRAID_BUNDLE::rampIn( double aS ) const
{
    if( !std::isfinite( aS ) )
        return aS;

    const double in = rampS( rampU( aS ) - m_ramp );

    return in;
}


double BRAID_BUNDLE::rampOut( double aS ) const
{
    if( !std::isfinite( aS ) )
        return aS;

    const double out = rampS( rampU( aS ) + m_ramp );

    return out;
}


std::vector<BRAID_BUNDLE::SPAN> BRAID_BUNDLE::viaFlats() const
{
    // Flat at the via pitch a via's reach either side of every place vias stand
    std::vector<SPAN> flats;
    const double      reach = m_viaReach;

    for( const WINDOW& w : m_windows )
        flats.push_back( { w.m_s0 - reach, w.m_s1 + reach } );

    for( const SPAN& under : m_underpasses )
    {
        flats.push_back( { under.m_s0 - reach, under.m_s0 + reach } );

        // (A layer change does not surface: no vias at its end)
        if( !( m_params.m_layerChange && under.m_s1 >= m_length - 1.0 ) )
            flats.push_back( { under.m_s1 - reach, under.m_s1 + reach } );
    }

    // The ends spread for the fans' hop vias, when asked
    if( m_params.m_spreadEnds[0] )
        flats.push_back( { -std::numeric_limits<double>::infinity(), 0.0 } );

    if( m_params.m_spreadEnds[1] )
        flats.push_back( { m_length, std::numeric_limits<double>::infinity() } );

    return flats;
}


std::vector<BRAID_BUNDLE::SPREAD> BRAID_BUNDLE::spreadsFor( std::vector<SPAN> aFlats ) const
{
    std::sort( aFlats.begin(), aFlats.end(),
               []( const SPAN& aA, const SPAN& aB )
               {
                   return aA.m_s0 < aB.m_s0;
               } );

    // Each flat stretch spreads on the last straight before it with room for a ramp and closes
    // on the first one after; flats whose ramps would meet are one
    std::vector<SPREAD> out;

    for( bool merged = true; merged; )
    {
        merged = false;
        out.clear();

        for( const SPAN& flat : aFlats )
        {
            const double s0 = rampBefore( flat.m_s0 );
            const double s1 = rampAfter( flat.m_s1 );
            const SPREAD z = { rampIn( s0 ), s0, s1, rampOut( s1 ) };

            if( !out.empty() && z.m_in < out.back().m_out + S_EPSILON )
            {
                out.back().m_s1 = std::max( out.back().m_s1, z.m_s1 );
                out.back().m_out = std::max( out.back().m_out, z.m_out );
                merged = true;
                continue;
            }

            out.push_back( z );
        }

        aFlats.clear();

        for( const SPREAD& z : out )
            aFlats.push_back( { z.m_s0, z.m_s1 } );
    }

    return out;
}


bool BRAID_BUNDLE::settle( const std::vector<VECTOR2D>& aSpine, const std::vector<VECTOR2D>& aCuts,
                           const std::vector<VECTOR2D>& aLoops )
{
    PHASE_TIMER timer( PH_SETTLE );

    // The windows and underpasses decide the spreads, the spreads what the probes see, the
    // probes the windows and underpasses: laid out again until the spreads cover every via.
    // What a spread found blocked on both layers that the lanes were not before (a hole the
    // tight bundle passed by) is remembered, and no window spreads over it again, so a window
    // cannot chase its own spread round.  Copper on one layer only a spread may cross.
    const std::vector<SPAN> before[2] = { m_blockedFront, m_blockedBack };

    auto remember =
            [&]()
            {
                const std::vector<SPAN>* now[2] = { &m_blockedFront, &m_blockedBack };

                for( int layer = 0; layer < 2; layer++ )
                {
                    for( const SPAN& span : *now[layer] )
                    {
                        // The part of it not blocked before, cut by what was
                        std::vector<SPAN> rest = { span };

                        for( const SPAN& old : before[layer] )
                        {
                            std::vector<SPAN> cut;

                            for( const SPAN& r : rest )
                            {
                                if( old.m_s1 <= r.m_s0 || old.m_s0 >= r.m_s1 )
                                {
                                    cut.push_back( r );
                                    continue;
                                }

                                if( old.m_s0 > r.m_s0 )
                                    cut.push_back( { r.m_s0, old.m_s0 } );

                                if( old.m_s1 < r.m_s1 )
                                    cut.push_back( { old.m_s1, r.m_s1 } );
                            }

                            rest = std::move( cut );
                        }

                        for( const SPAN& r : rest )
                        {
                            for( const SPAN& other : *now[1 - layer] )
                            {
                                const double a = std::max( r.m_s0, other.m_s0 );
                                const double b = std::min( r.m_s1, other.m_s1 );

                                if( a <= b )
                                    m_spreadBlocked.push_back( { a, b } );
                            }
                        }
                    }
                }
            };

    for( int round = 0; round < MAX_SETTLE_ROUNDS; round++ )
    {
        layoutWindows();

        if( m_uniform || m_pitch == m_tight )
            return true;

        // Settled when the lanes stand spread a via's reach round every via already: the
        // probes saw the copper as it is, and it has the room the vias need
        const std::vector<SPAN> flats = viaFlats();
        bool                    covered = true;

        for( const SPAN& want : flats )
        {
            bool inside = false;

            for( const SPREAD& z : m_spreads )
                inside |= z.m_s0 <= want.m_s0 + S_EPSILON && want.m_s1 <= z.m_s1 + S_EPSILON;

            covered &= inside;
        }

        // A spread with no straight to close on before an end of the body would meet the fans
        // spread, which the body was not cut back for: not settled, so one pitch throughout
        if( covered )
        {
            for( const SPREAD& z : m_spreads )
            {
                if( ( !std::isfinite( z.m_s0 ) && !m_params.m_spreadEnds[0] )
                    || ( !std::isfinite( z.m_s1 ) && !m_params.m_spreadEnds[1] ) )
                {
                    return false;
                }
            }

            return true;
        }

        // Out to the next step but one: a via that moves a hair as the probes follow the new
        // spread (cells are cut at its ramps) is still covered, and the rounds end
        std::vector<SPAN> snapped;

        for( const SPAN& flat : flats )
        {
            snapped.push_back( { ( std::floor( flat.m_s0 / m_step ) - 1.0 ) * m_step,
                                 ( std::ceil( flat.m_s1 / m_step ) + 1.0 ) * m_step } );
        }

        const std::vector<SPREAD> spreads = spreadsFor( snapped );

        m_spreads = spreads;

        PHASE_TIMER roundTimer( PH_SETTLE_ROUND );
        geometry( aSpine );
        flagCuts( aCuts, aLoops );
        remember();
    }

    layoutWindows();
    return false;
}


double BRAID_BUNDLE::laneAt( int aNet, double aS ) const
{
    double lane = m_plan->LaneAt( aNet, 0 );

    // The motion in rampU()'s measure: on a corner the inside lane moves no steeper than on a
    // straight (the same as aS on straights)
    for( const WINDOW& w : m_windows )
    {
        double a = m_plan->LaneAt( aNet, w.m_stage );
        double b = m_plan->LaneAt( aNet, w.m_stage + 1 );
        double m0 = rampU( w.m_s0 ) + m_lead;
        double m1 = rampU( w.m_s1 ) - m_lead;
        double u = rampU( aS );

        if( u <= m0 )
            return a;

        if( u < m1 )
            return a + ( b - a ) * smoothstep( ( u - m0 ) / ( m1 - m0 ) );

        lane = b;
    }

    return lane;
}


VECTOR2D BRAID_BUNDLE::PATH::VertexAt( int aVertex, double aOffset ) const
{
    const int last = (int) m_pts.size() - 1;

    if( aVertex <= 0 )
        return m_pts.front() + m_normal.front() * aOffset;

    if( aVertex >= last )
        return m_pts.back() + m_normal.back() * aOffset;

    // The miter: the exact corner of the two offset segments
    const VECTOR2D& n0 = m_normal[aVertex - 1];
    const VECTOR2D& n1 = m_normal[aVertex];
    VECTOR2D        miter = ( n0 + n1 ) / ( 1.0 + n0.Dot( n1 ) );

    return m_pts[aVertex] + miter * aOffset;
}


const BRAID_BUNDLE::PATH::ARC* BRAID_BUNDLE::PATH::ArcAt( double aS ) const
{
    auto it = std::upper_bound( m_arcs.begin(), m_arcs.end(), aS,
                                []( double aV, const ARC& aArc )
                                {
                                    return aV < aArc.m_s0 - S_EPSILON;
                                } );

    if( it == m_arcs.begin() )
        return nullptr;

    --it;
    return aS <= it->m_s1 + S_EPSILON ? &*it : nullptr;
}


VECTOR2D BRAID_BUNDLE::PATH::PointAt( double aS, double aOffset ) const
{
    // On a corner kept as its arc: on the arc concentric with it, aOffset to the left
    if( const ARC* arc = ArcAt( aS ) )
    {
        const double u = std::clamp( ( aS - arc->m_s0 ) / ( arc->m_s1 - arc->m_s0 ), 0.0, 1.0 );
        const double left = arc->m_sweep > 0.0 ? 1.0 : -1.0;
        const double scale = ( arc->m_radius - left * aOffset ) / arc->m_radius;

        return arc->m_centre + rotate( arc->m_from, arc->m_sweep * u ) * scale;
    }

    const int segs = (int) m_tangent.size();
    int       j = (int) ( std::upper_bound( m_cum.begin(), m_cum.end(), aS ) - m_cum.begin() ) - 1;

    j = std::clamp( j, 0, segs - 1 );

    if( std::abs( aS - m_cum[j] ) < S_EPSILON )
        return VertexAt( j, aOffset );

    if( std::abs( aS - m_cum[j + 1] ) < S_EPSILON )
        return VertexAt( j + 1, aOffset );

    // Past either end the spine runs on straight
    return m_pts[j] + m_tangent[j] * ( aS - m_cum[j] ) + m_normal[j] * aOffset;
}


void BRAID_BUNDLE::buildRuns( const std::vector<PAD_END>& aStart,
                              const std::vector<PAD_END>& aEnd, const std::set<int>& aStayDown )
{
    PHASE_TIMER timer( PH_RUNS );

    m_runs.clear();

    // Every net samples the same arclengths: the spine's vertices, the window bounds and the
    // motion inside each window.  Shared samples keep the sampled lanes a blend of the same
    // two orders, so they cannot cross between samples either.
    std::vector<double> samples = { 0.0, m_length };

    for( size_t j = 1; j + 1 < m_sp.m_cum.size(); j++ )
        samples.push_back( m_sp.m_cum[j] );

    for( const SPAN& under : m_underpasses )
    {
        samples.push_back( under.m_s0 );
        samples.push_back( under.m_s1 );
    }

    // Where nets leave along the way: every lane has a vertex there, so a lane ending at its
    // exit (mid-chord of a curve or a ramp) runs on the same chords as its neighbours
    for( const EXIT& exit : m_exits )
    {
        if( exit.m_s > 0.0 && exit.m_s < m_length )
            samples.push_back( exit.m_s );
    }

    // Where the lanes spread and close: the chords the ramps were made for
    for( double s : rampSamples() )
    {
        if( s > 0.0 && s < m_length )
            samples.push_back( s );
    }

    for( const WINDOW& w : m_windows )
    {
        // (in rampU()'s measure, as laneAt() moves the lanes)
        double m0 = rampU( w.m_s0 ) + m_lead;
        double m1 = rampU( w.m_s1 ) - m_lead;
        // As fine as the chord error asks for a lane crossing the whole bundle: a smoothstep
        // over n steps strays at most shift * 6 / ( 8 n^2 ) from its chords
        const double shift = ( m_lanes - 1 ) * (double) m_pitch;
        const int    byError = (int) std::ceil(
                std::sqrt( 0.75 * shift / std::max( 1, m_params.m_fan.m_chordError ) ) );
        int          steps = std::clamp( std::max( (int) std::ceil( ( m1 - m0 ) / ( m_pitch / 2.0 ) ),
                                                   byError ),
                                         8, MAX_WINDOW_STEPS );

        samples.push_back( w.m_s0 );
        samples.push_back( w.m_s1 );

        for( int k = 0; k <= steps; k++ )
            samples.push_back( rampS( m0 + ( m1 - m0 ) * k / steps ) );
    }

    std::sort( samples.begin(), samples.end() );

    std::vector<double> unique;

    for( double s : samples )
    {
        if( unique.empty() || s - unique.back() > S_EPSILON )
            unique.push_back( s );
    }

    samples = std::move( unique );

    // Arcs: where the lanes move, and where every lane's biarcs meet there (each motion's
    // joints shared by all its lanes, as the chords' samples are)
    m_bodyArcs.clear();
    m_bodyStrokes.clear();

    const bool          arcs = m_params.m_fan.m_arcs;
    std::vector<SPAN>   motion;
    std::vector<double> nodes;

    if( arcs )
    {
        motion = motionSpans();

        for( const SPAN& span : motion )
        {
            // The lanes moving furthest each way: the others move the same way less (a ramp
            // scales every offset alike, a window blends two lanes by one smoothstep), so where
            // these fit, they do
            std::vector<BRAID_ARCS::CURVE> curves;
            int                            most[2] = { -1, -1 };
            double                         moves[2] = { 0.0, 0.0 };

            for( int net : m_plan->StartOrder() )
            {
                const double move = offsetOf( laneAt( net, span.m_s1 ), span.m_s1 )
                                    - offsetOf( laneAt( net, span.m_s0 ), span.m_s0 );
                const int    way = move >= 0.0 ? 0 : 1;

                if( std::abs( move ) > moves[way] )
                {
                    moves[way] = std::abs( move );
                    most[way] = net;
                }
            }

            for( int net : most )
            {
                if( net < 0 )
                    continue;

                curves.push_back(
                        [this, net]( double aS )
                        {
                            return pointAt( aS, offsetOf( laneAt( net, aS ), aS ) );
                        } );
            }

            for( double s : BRAID_ARCS::Nodes( curves, span.m_s0, span.m_s1,
                                               m_params.m_fan.m_chordError ) )
            {
                nodes.push_back( s );
            }
        }
    }

    auto padOf =
            []( const std::vector<PAD_END>& aPads, int aNet )
            {
                for( const PAD_END& pad : aPads )
                {
                    if( pad.m_net == aNet )
                        return pad.m_pos;
                }

                return VECTOR2I();
            };

    for( int net : m_plan->StartOrder() )
    {
        RUN run;
        run.m_net = net;
        run.m_startPad = padOf( aStart, net );
        run.m_endPad = padOf( aEnd, net );

        auto lanePoint =
                [&]( double aS )
                {
                    return toGrid( pointAt( aS, offsetOf( laneAt( net, aS ), aS ) ) );
                };

        auto stretch =
                [&]( double aA, double aB )
                {
                    std::vector<VECTOR2I> pts = { lanePoint( aA ) };

                    for( double s : samples )
                    {
                        if( s > aA + S_EPSILON && s < aB - S_EPSILON )
                            pts.push_back( lanePoint( s ) );
                    }

                    pts.push_back( lanePoint( aB ) );
                    return simplify( pts );
                };

        // The stretches on each layer: front, back, front, ... from the net's back spans
        std::vector<std::pair<double, double>> spans;
        double                                 cursor = 0.0;

        run.m_backSpans = backSpansOf( net );

        // A net leaving along the way ends there (peel-offs): on the back layer when it leaves
        // from a back stretch
        const double endS = bodyEndOf( net );

        if( endS < m_length - S_EPSILON )
        {
            std::vector<SPAN> clipped;

            for( SPAN back : run.m_backSpans )
            {
                if( back.m_s0 >= endS - S_EPSILON )
                    continue;

                back.m_s1 = std::min( back.m_s1, endS );
                clipped.push_back( back );
            }

            run.m_backSpans = std::move( clipped );
        }

        // A net of the last stage landing on a pad on the other layer stays down to it
        if( aStayDown.count( net ) && !run.m_backSpans.empty() )
            run.m_backSpans.back().m_s1 = m_length;

        for( const SPAN& back : run.m_backSpans )
        {
            spans.emplace_back( cursor, back.m_s0 );
            spans.emplace_back( back.m_s0, back.m_s1 );
            cursor = back.m_s1;
        }

        if( cursor < endS - S_EPSILON || run.m_backSpans.empty() )
            spans.emplace_back( cursor, endS );

        run.m_bodyStart = lanePoint( 0.0 );
        run.m_bodyEnd = lanePoint( endS );
        run.m_bodyEndS = endS;
        run.m_bodyEndsDown = spans.size() % 2 == 0;

        // The body only: the fans join the pads to its ends (buildFans())
        for( size_t i = 0; i < spans.size(); i++ )
        {
            std::vector<VECTOR2I> pts = stretch( spans[i].first, spans[i].second );

            if( i > 0 )
            {
                PIECE via;
                via.m_kind = PIECE_KIND::VIA;
                via.m_pos = pts.front();
                run.m_pieces.push_back( via );
            }

            PIECE track;
            track.m_kind = PIECE_KIND::TRACK;
            track.m_layer = ( i % 2 == 1 ) ? m_params.m_backLayer : m_params.m_frontLayer;
            track.m_line = chainOf( pts );
            run.m_pieces.push_back( track );

            if( arcs )
            {
                m_bodyArcs[net].push_back( laneArcs( net, spans[i].first, spans[i].second,
                                                     motion, nodes ) );
            }
        }

        m_runs.push_back( std::move( run ) );
    }
}


std::vector<BRAID_BUNDLE::SPAN> BRAID_BUNDLE::motionSpans() const
{
    std::vector<SPAN> out;

    auto add =
            [&]( double aA, double aB )
            {
                aA = std::max( aA, 0.0 );
                aB = std::min( aB, m_length );

                if( std::isfinite( aA ) && std::isfinite( aB ) && aB - aA > S_EPSILON )
                    out.push_back( { aA, aB } );
            };

    for( const SPREAD& z : m_spreads )
    {
        add( z.m_in, z.m_s0 );
        add( z.m_s1, z.m_out );
    }

    // (the leads in rampU()'s measure, as laneAt() takes them)
    for( const WINDOW& w : m_windows )
        add( rampS( rampU( w.m_s0 ) + m_lead ), rampS( rampU( w.m_s1 ) - m_lead ) );

    std::sort( out.begin(), out.end(),
               []( const SPAN& aA, const SPAN& aB )
               {
                   return aA.m_s0 < aB.m_s0;
               } );

    return out;
}


SHAPE_LINE_CHAIN BRAID_BUNDLE::laneArcs( int aNet, double aS0, double aS1,
                                         const std::vector<SPAN>& aMotion,
                                         const std::vector<double>& aNodes ) const
{
    auto lane =
            [this, aNet]( double aS )
            {
                return pointAt( aS, offsetOf( laneAt( aNet, aS ), aS ) );
            };

    auto movingAt =
            [&]( double aS ) -> const SPAN*
            {
                for( const SPAN& span : aMotion )
                {
                    if( aS > span.m_s0 && aS < span.m_s1 )
                        return &span;
                }

                return nullptr;
            };

    // Where a piece may end: the stretch's ends, the corners' arcs' ends, the spine's other
    // vertices (on a straight a vertex is a corner of the lane: its miter), where the lanes
    // start and stop moving
    std::vector<double> breaks = { aS0, aS1 };

    auto inside =
            [&]( double aS )
            {
                return aS > aS0 + S_EPSILON && aS < aS1 - S_EPSILON;
            };

    for( const PATH::ARC& arc : m_sp.m_arcs )
    {
        for( double s : { arc.m_s0, arc.m_s1 } )
        {
            if( inside( s ) )
                breaks.push_back( s );
        }
    }

    for( size_t j = 1; j + 1 < m_sp.m_cum.size(); j++ )
    {
        const double     s = m_sp.m_cum[j];
        const PATH::ARC* arc = m_sp.ArcAt( s );

        if( inside( s ) && ( !arc || s <= arc->m_s0 + S_EPSILON || s >= arc->m_s1 - S_EPSILON ) )
            breaks.push_back( s );
    }

    for( const SPAN& span : aMotion )
    {
        for( double s : { span.m_s0, span.m_s1 } )
        {
            if( inside( s ) )
                breaks.push_back( s );
        }
    }

    std::sort( breaks.begin(), breaks.end() );

    std::vector<double> unique;

    for( double s : breaks )
    {
        if( unique.empty() || s - unique.back() > S_EPSILON )
            unique.push_back( s );
    }

    unique.back() = aS1;

    SHAPE_LINE_CHAIN chain;
    chain.Append( toGrid( lane( aS0 ) ) );

    for( size_t k = 0; k + 1 < unique.size(); k++ )
    {
        const double     a = unique[k];
        const double     b = unique[k + 1];
        const double     mid = ( a + b ) / 2.0;
        const VECTOR2I   end = toGrid( lane( b ) );
        const PATH::ARC* arc = m_sp.ArcAt( mid );

        if( const SPAN* span = movingAt( mid ) )
        {
            // (hero finding 4) A ramp over a corner: neighbouring lanes there are not scaled
            // copies of one another, so their fits' errors do not agree; the whole motion
            // fitted that much closer
            bool crossing = false;

            for( size_t j = 0; j < m_sp.m_onArc.size() && j + 1 < m_sp.m_cum.size(); j++ )
            {
                crossing |= m_sp.m_onArc[j] && m_sp.m_cum[j] < span->m_s1
                            && m_sp.m_cum[j + 1] > span->m_s0;
            }

            const int error = crossing ? std::max( 1, m_params.m_fan.m_chordError / CORNER_FIT_SHARE )
                                       : m_params.m_fan.m_chordError;

            BRAID_ARCS::AppendCurve( chain, lane, a, b, end, error, aNodes, span->m_s0,
                                     span->m_s1 );
        }
        else if( arc )
        {
            // Concentric with the spine's arc, the lane's offset fixed there
            BRAID_ARCS::AppendArc( chain, toGrid( lane( mid ) ), end );
        }
        else
        {
            // A straight, or a corner left as chords: its vertices
            for( size_t j = 1; j + 1 < m_sp.m_cum.size(); j++ )
            {
                if( m_sp.m_cum[j] > a + S_EPSILON && m_sp.m_cum[j] < b - S_EPSILON )
                    BRAID_ARCS::AppendLine( chain, toGrid( lane( m_sp.m_cum[j] ) ) );
            }

            BRAID_ARCS::AppendLine( chain, end );
        }
    }

    return chain;
}


void BRAID_BUNDLE::arcify( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd )
{
    PHASE_TIMER timer( PH_ARCS );

    const double tolerance = std::max( 1, m_params.m_fan.m_chordError );
    const double corner = 1.5 * m_params.m_fan.m_arcStep;

    // No fitted arc tighter than the fans bend
    const double least = BRAID_FAN::MinRadius( m_params );

    // A track piece as laid: its fit's level (0 as fitted, 1 fitted closer, 2 its chords)
    struct LAID
    {
        PIECE* m_piece;
        int    m_net;
        bool   m_body;
        int    m_level;
        BOX2I  m_box;
    };

    std::vector<LAID>                      laid;
    std::vector<std::pair<int, VECTOR2I>>  vias;

    for( RUN& run : m_runs )
    {
        auto   it = m_bodyArcs.find( run.m_net );
        size_t body = 0;

        for( PIECE& piece : run.m_pieces )
        {
            if( piece.m_kind == PIECE_KIND::VIA )
            {
                vias.emplace_back( run.m_net, piece.m_pos );
                continue;
            }

            piece.m_chords = piece.m_line;

            const bool isBody = !piece.m_fan && it != m_bodyArcs.end() && body < it->second.size();

            // Concentric arcs and lines, biarcs where the lanes move (laneArcs())
            if( isBody )
                piece.m_line = it->second[body++];

            laid.push_back( { &piece, run.m_net, isBody, 0, BOX2I() } );
        }
    }

    // The rest (a fan's, a peel's, a walked piece) fitted to their chords, a walk's corners and
    // the staircase's turns kept sharp; leaving and joining a lane's straight along it
    auto endTangent =
            []( const LAID& aLaid, bool aAtEnd ) -> VECTOR2D
            {
                const SHAPE_LINE_CHAIN& line = aLaid.m_piece->m_line;
                const int               n = line.PointCount();

                if( !aLaid.m_body || n < 2 )
                    return VECTOR2D();

                const int k = aAtEnd ? n - 2 : 0;

                if( line.IsArcSegment( k ) )
                    return VECTOR2D();

                const VECTOR2D d = VECTOR2D( line.CPoint( k + 1 ) ) - VECTOR2D( line.CPoint( k ) );
                return d / d.EuclideanNorm();
            };

    for( size_t i = 0; i < laid.size(); i++ )
    {
        LAID& l = laid[i];

        if( !l.m_body )
        {
            PIECE&   piece = *l.m_piece;
            VECTOR2D in;
            VECTOR2D out;

            if( i > 0 && laid[i - 1].m_net == l.m_net
                && laid[i - 1].m_piece->m_line.CLastPoint() == piece.m_chords.CPoint( 0 ) )
            {
                in = endTangent( laid[i - 1], true );
            }

            if( i + 1 < laid.size() && laid[i + 1].m_net == l.m_net
                && laid[i + 1].m_piece->m_line.CPoint( 0 ) == piece.m_chords.CLastPoint() )
            {
                out = endTangent( laid[i + 1], false );
            }

            piece.m_line = BRAID_ARCS::FromChords( piece.m_chords, tolerance, least, corner, in,
                                                   out );
        }

        l.m_box = l.m_piece->m_line.BBox();
    }

    m_bodyArcs.clear();
    m_bodyStrokes.clear();

    // The arcs keep every spacing the chords kept: a piece whose fit comes nearer another net's
    // copper or pad than the spacing, and nearer than its chords did, is fitted closer, then
    // left as its chords.  (Fitted within the chord error either side, neighbours a spacing
    // apart on their chords could each stray a little toward the other.)
    const double trackGap = m_params.m_trackWidth + m_params.m_clearance;
    const double viaGap = m_params.m_viaDiameter / 2.0 + m_params.m_trackWidth / 2.0
                          + ( m_params.m_viaClearance > 0 ? m_params.m_viaClearance
                                                          : m_params.m_clearance );
    const double padGap = m_params.m_trackWidth / 2.0 + m_params.m_clearance;

    // Nearest points are integers: half a nanometre either way is the same
    constexpr double SLACK = 0.5;

    // An arc's chords for the pads' distance stand within this of it, inside it (a first look
    // within the coarser)
    constexpr int PAD_CHORDS = 100;
    constexpr int PAD_COARSE = 2000;

    auto onLayer =
            []( const PAD_END& aPad, int aLayer, int aFront, int aBack )
            {
                return ( aPad.m_onFront && aLayer == aFront ) || ( aPad.m_onBack && aLayer == aBack )
                       || ( aPad.m_ownLayer >= 0 && aLayer == aPad.m_ownLayer );
            };

    auto padDistance =
            []( const PAD_END& aPad, const std::vector<SEG>& aSegs )
            {
                double best = std::numeric_limits<double>::max();

                for( const SEG& seg : aSegs )
                    best = std::min( best, BRAID_FAN::PadDistance( aPad, seg ) );

                return best;
            };

    // Each piece's strokes, as laid and as chords, measured with their boxes
    std::vector<std::unique_ptr<BRAID_ARCS::STROKES>> strokes( laid.size() );
    std::vector<std::unique_ptr<BRAID_ARCS::STROKES>> chords( laid.size() );

    auto strokesOf =
            [&]( size_t aI ) -> const BRAID_ARCS::STROKES&
            {
                if( !strokes[aI] )
                    strokes[aI] = std::make_unique<BRAID_ARCS::STROKES>( laid[aI].m_piece->m_line );

                return *strokes[aI];
            };

    auto chordsOf =
            [&]( size_t aI ) -> const BRAID_ARCS::STROKES&
            {
                if( !chords[aI] )
                    chords[aI] = std::make_unique<BRAID_ARCS::STROKES>( laid[aI].m_piece->m_chords );

                return *chords[aI];
            };

    // Until nothing comes nearer than its chords did: each piece is fitted closer at most once,
    // then left as its chords, so this ends (a piece made chords can bring a neighbour's arcs
    // into question: they are looked at again)
    std::vector<bool> dirty( laid.size(), true );   // To look at: all, then what changed and
                                                    // what is near it

    for( int round = 0; round < 2 * (int) laid.size() + 2; round++ )
    {
        std::vector<bool> bad( laid.size(), false );

        // The body's arcs are its lanes' own, concentric where the spine turns, a spacing apart
        // as the lanes are (its chords, chords of concentric arcs, are not quite): only the
        // fans, the peels and the walks are fitted again
        for( size_t i = 0; i < laid.size(); i++ )
        {
            if( laid[i].m_body || laid[i].m_level == 2 || !dirty[i] )
                continue;

            const PIECE& a = *laid[i].m_piece;

            for( size_t j = 0; j < laid.size(); j++ )
            {
                const PIECE& b = *laid[j].m_piece;

                if( j == i || laid[i].m_net == laid[j].m_net || a.m_layer != b.m_layer )
                    continue;

                BOX2I box = laid[i].m_box;
                box.Inflate( KiROUND( trackGap ) + 1 );

                if( !box.Intersects( laid[j].m_box ) )
                    continue;

                const double d = BRAID_ARCS::Distance( strokesOf( i ), strokesOf( j ), trackGap );

                if( d >= trackGap - SLACK )
                    continue;

                if( d >= BRAID_ARCS::Distance( chordsOf( i ), chordsOf( j ), trackGap ) - SLACK )
                    continue;

                bad[i] = true;
                break;
            }

            if( bad[i] )
                continue;

            BOX2I box = laid[i].m_box;
            box.Inflate( KiROUND( std::max( viaGap, padGap ) ) + m_params.m_viaDiameter
                         + m_params.m_trackWidth );

            for( const auto& [net, pos] : vias )
            {
                if( bad[i] || net == laid[i].m_net || !box.Contains( pos ) )
                    continue;

                const double d = BRAID_ARCS::Distance( strokesOf( i ), pos, viaGap );

                if( d < viaGap - SLACK
                    && d < BRAID_ARCS::Distance( chordsOf( i ), pos, viaGap ) - SLACK )
                {
                    bad[i] = true;
                }
            }

            // The pads: measured on the arcs' chords a micrometre inside them, then (near) on
            // chords within PAD_CHORDS of them
            std::vector<SEG> coarse;
            std::vector<SEG> fine;

            for( const std::vector<PAD_END>* list : { &aStart, &aEnd } )
            {
                for( const PAD_END& pad : *list )
                {
                    // A fan keeps off the other nets' pads
                    if( bad[i] || pad.m_net == laid[i].m_net
                        || !onLayer( pad, a.m_layer, m_params.m_frontLayer, m_params.m_backLayer ) )
                    {
                        continue;
                    }

                    BOX2I padBox( pad.m_pos );
                    padBox.Inflate( std::max( pad.m_size.x, pad.m_size.y ) );

                    if( !box.Intersects( padBox ) )
                        continue;

                    // Its copper within its half diagonal of its centre: far enough off, done
                    const double half = std::hypot( pad.m_size.x, pad.m_size.y ) / 2.0;

                    if( BRAID_ARCS::Distance( strokesOf( i ), pad.m_pos, padGap + half + 1.0 )
                        >= padGap + half )
                    {
                        continue;
                    }

                    if( coarse.empty() )
                        coarse = BRAID_ARCS::Segments( a.m_line, PAD_COARSE );

                    if( padDistance( pad, coarse ) - PAD_COARSE >= padGap - SLACK )
                        continue;

                    if( fine.empty() )
                        fine = BRAID_ARCS::Segments( a.m_line, PAD_CHORDS );

                    const double d = padDistance( pad, fine ) - PAD_CHORDS;

                    if( d < padGap - SLACK
                        && d < padDistance( pad, BRAID_ARCS::Segments( a.m_chords, 1 ) ) - SLACK )
                    {
                        bad[i] = true;
                    }
                }
            }
        }

        bool any = false;

        std::fill( dirty.begin(), dirty.end(), false );

        for( size_t i = 0; i < laid.size(); i++ )
        {
            if( !bad[i] )
                continue;

            for( size_t j = 0; j < laid.size(); j++ )
            {
                BOX2I near = laid[i].m_box;
                near.Inflate( KiROUND( trackGap ) + 1 );
                dirty[j] = dirty[j] || near.Intersects( laid[j].m_box );
            }

            any = true;

            LAID&  l = laid[i];
            PIECE& piece = *l.m_piece;

            l.m_level++;

            if( l.m_level >= 2 )
                piece.m_line = piece.m_chords;
            else
                piece.m_line = BRAID_ARCS::FromChords( piece.m_chords, tolerance / 4.0, least,
                                                       corner, VECTOR2D(), VECTOR2D(), tolerance );

            l.m_box = piece.m_line.BBox();
            strokes[i].reset();
        }

        if( !any )
            break;
    }
}


// ---- Peel-offs ----


const BRAID_BUNDLE::EXIT* BRAID_BUNDLE::ExitOf( int aNet ) const
{
    for( const EXIT& exit : m_exits )
    {
        if( exit.m_net == aNet )
            return &exit;
    }

    return nullptr;
}


double BRAID_BUNDLE::bodyEndOf( int aNet ) const
{
    const EXIT* exit = ExitOf( aNet );

    return exit ? std::min( exit->m_s, m_length ) : m_length;
}


void BRAID_BUNDLE::LaneOffsets( double aS, double& aLo, double& aHi ) const
{
    aLo = 0.0;
    aHi = 0.0;

    if( !m_plan || m_sp.m_pts.size() < 2 )
        return;

    bool any = false;

    for( int net : m_plan->StartOrder() )
    {
        if( aS > bodyEndOf( net ) + S_EPSILON )
            continue;

        const double offset = offsetOf( laneAt( net, aS ), aS );

        aLo = any ? std::min( aLo, offset ) : offset;
        aHi = any ? std::max( aHi, offset ) : offset;
        any = true;
    }
}


bool BRAID_BUNDLE::parallelRow( const std::vector<VECTOR2D>& aPts, const std::vector<PAD_END>& aEnd,
                                const std::vector<int>& aStart ) const
{
    const PARAMS::PEEL_PARAMS& peel = m_params.m_peel;

    if( !peel.m_rowAlongside || aPts.size() < 2 )
        return false;

    std::vector<VECTOR2D> centres;

    for( int net : aStart )
    {
        for( const PAD_END& pad : aEnd )
        {
            if( pad.m_net == net && !peel.m_toEnd.count( net ) )
                centres.emplace_back( pad.m_pos );
        }
    }

    if( (int) centres.size() < std::max( 2, peel.m_rowPads ) )
        return false;

    VECTOR2D mean( 0, 0 );

    for( const VECTOR2D& c : centres )
        mean += c / (double) centres.size();

    double sxx = 0.0, syy = 0.0, sxy = 0.0;

    for( const VECTOR2D& c : centres )
    {
        sxx += ( c.x - mean.x ) * ( c.x - mean.x );
        syy += ( c.y - mean.y ) * ( c.y - mean.y );
        sxy += ( c.x - mean.x ) * ( c.y - mean.y );
    }

    const double   theta = 0.5 * std::atan2( 2.0 * sxy, sxx - syy );
    const VECTOR2D axis( std::cos( theta ), std::sin( theta ) );
    const VECTOR2D normal( -axis.y, axis.x );
    double         spread = 0.0, thick = 0.0;

    for( const VECTOR2D& c : centres )
    {
        spread = std::max( spread, std::abs( ( c - mean ).Dot( axis ) ) );
        thick = std::max( thick, std::abs( ( c - mean ).Dot( normal ) ) );
    }

    // A row (not a field), along the spine's last stretch, all of it to one side of it
    const VECTOR2D a = aPts[aPts.size() - 2];
    const VECTOR2D b = aPts.back();
    const VECTOR2D t = ( b - a ) / std::max( 1.0, ( b - a ).EuclideanNorm() );
    const VECTOR2D n( -t.y, t.x );
    int            sides[2] = { 0, 0 };

    for( const VECTOR2D& c : centres )
        sides[( c - b ).Dot( n ) > 0.0 ? 1 : 0]++;

    const bool row = thick < 0.25 * spread;
    const bool along = std::abs( axis.Dot( t ) ) >= std::cos( peel.m_rowAngle * M_PI / 180.0 );
    const bool oneSide = sides[0] == 0 || sides[1] == 0;

    return row && along && oneSide;
}


std::unique_ptr<BRAID_EXITS> BRAID_BUNDLE::exitsAlong( const std::vector<VECTOR2D>& aPts,
                                                       const std::vector<PAD_END>& aEnd,
                                                       const std::vector<int>& aStart,
                                                       const std::map<int, BRAID_EXITS::SIDE>* aSides ) const
{
    if( aPts.size() < 2 )
        return nullptr;

    const PARAMS::PEEL_PARAMS& peel = m_params.m_peel;
    const double pitch = m_params.m_trackWidth + std::max( m_params.m_laneGap, m_params.m_clearance )
                         + PITCH_HEADROOM;
    const double peelLength = peel.m_peelLength > 0 ? peel.m_peelLength : PEEL_PITCHES * pitch;

    // Samples at fixed arclengths from the start, each with its segment's direction, mirrored
    const std::vector<double> cum = arclengths( aPts );
    const double              total = cum.back();
    const double              step = std::max( { 1.0, EXIT_SAMPLE_PITCHES * pitch,
                                                 total / MAX_EXIT_SAMPLES } );

    BRAID_EXITS::SPINE spine;

    auto sample =
            [&]( double aS )
            {
                VECTOR2D t;
                VECTOR2D p = pointAlong( aPts, cum, aS, &t );

                spine.m_points.emplace_back( -p.x, p.y );
                spine.m_tangents.emplace_back( -t.x, t.y );
                spine.m_arc.push_back( aS );
            };

    for( double s = 0.0; s < total - step / 4.0; s += step )
        sample( s );

    sample( total );

    // The lengths behind the placement, from the bundle's: a net leaves clear of the body's
    // runways at both ends, and a stage that moves it ends a via's reach before it leaves
    BRAID_EXITS::PARAMS params = BRAID_EXITS::PARAMS::ForPitch( pitch, peelLength );
    const double room = peel.m_endRoom > 0 ? (double) peel.m_endRoom
                                           : std::max( m_runway, 2.0 * pitch );

    params.m_exitMin = std::max( params.m_exitMin, room );
    params.m_endMargin = std::max( params.m_endMargin,
                                   peel.m_endRoom > 0 ? room : room + 2.0 * peelLength );
    params.m_exitMargin = std::max( params.m_exitMargin, m_viaReach );

    // A row alongside: its last nets leave right up to the end (no end fan to keep clear of)
    const bool row = parallelRow( aPts, aEnd, aStart );

    if( row && peel.m_endRoom <= 0 )
        params.m_endMargin = std::min( params.m_endMargin, room );

    params.m_aheadRatio = peel.m_peelNearEnd || row ? peel.m_aheadRatio
                                                    : -std::numeric_limits<double>::max();
    params.m_endZone = peel.m_endZone > 0 ? (double) peel.m_endZone
                                          : std::max( params.m_endZone,
                                                      params.m_endMargin + 2.0 * pitch );

    std::vector<BRAID_EXITS::NET> nets;

    for( int net : aStart )
    {
        const PAD_END* pad = nullptr;

        for( const PAD_END& end : aEnd )
        {
            if( end.m_net == net )
                pad = &end;
        }

        if( !pad )
            return nullptr;

        BRAID_EXITS::NET n;
        n.m_net = net;
        n.m_dest = VECTOR2D( -(double) pad->m_pos.x, (double) pad->m_pos.y );
        n.m_eitherLayer = pad->m_onFront && pad->m_onBack;

        if( auto it = peel.m_nudges.find( net ); it != peel.m_nudges.end() )
            n.m_peel += it->second;

        if( auto it = m_pushes.find( net ); it != m_pushes.end() )
            n.m_peel += it->second;

        if( peel.m_toEnd.count( net ) )
        {
            n.m_side = BRAID_EXITS::SIDE::END;
        }
        else if( aSides )
        {
            if( auto it = aSides->find( net ); it != aSides->end() )
                n.m_side = it->second;
        }

        nets.push_back( n );
    }

    return std::make_unique<BRAID_EXITS>( spine, nets, params );
}


void BRAID_BUNDLE::schedulePeels( const std::vector<PAD_END>& aEnd,
                                  const std::vector<VECTOR2D>& aSpine,
                                  const std::vector<VECTOR2D>& aCuts,
                                  const std::vector<VECTOR2D>& aLoops )
{
    PHASE_TIMER timer( PH_EXITS );

    const PARAMS::PEEL_PARAMS& peel = m_params.m_peel;

    m_peelLength = peel.m_peelLength > 0 ? (double) peel.m_peelLength : PEEL_PITCHES * m_tight;

    // One schedule of the stages as they stand: the exits placed with them, those that land in
    // an underpass with a pad on the front layer pushed past it (the net surfaces with the
    // others and leaves on the front layer: no via of its own)
    auto schedule =
            [&]()
            {
                m_pushes.clear();

                for( int push = 0; push <= MAX_EXIT_PUSHES; push++ )
                {
                    std::unique_ptr<BRAID_EXITS> exits = exitsAlong( m_sp.m_pts, aEnd,
                                                                     m_plan->StartOrder(), &m_sides );

                    if( !exits || !exits->IsValid() )
                        return false;

                    std::vector<BRAID_PLAN::STAGE_WINDOW> windows;

                    for( const WINDOW& w : m_windows )
                        windows.push_back( { w.m_s0, w.m_s1 } );

                    if( !m_plan->Schedule( *exits, windows ) )
                        return false;

                    bool moved = false;

                    for( const BRAID_EXITS::EXIT& e : m_plan->Exits() )
                    {
                        if( e.m_side == BRAID_EXITS::SIDE::END || push == MAX_EXIT_PUSHES )
                            continue;

                        bool back = false;

                        for( const PAD_END& pad : aEnd )
                            back |= pad.m_net == e.m_net && pad.m_onBack;

                        for( const SPAN& under : m_underpasses )
                        {
                            if( !back && e.m_s > under.m_s0 - m_viaReach && e.m_s < under.m_s1 + m_viaReach )
                            {
                                m_pushes[e.m_net] += under.m_s1 + exits->Params().m_exitMargin - e.m_s;
                                moved = true;
                            }
                        }
                    }

                    if( !moved )
                        break;
                }

                return true;
            };

    auto late =
            [&]()
            {
                for( const BRAID_EXITS::PROBLEM& p : m_plan->Problems() )
                {
                    if( p.m_kind == BRAID_EXITS::PROBLEM_KIND::LATE
                        || p.m_kind == BRAID_EXITS::PROBLEM_KIND::PAST_END )
                    {
                        return true;
                    }
                }

                return false;
            };

    // Where each net leaves, as the probes should see it
    auto goneNow =
            [&]()
            {
                std::map<int, double> gone;

                if( peel.m_narrowing == PARAMS::PEEL_PARAMS::NARROWING::FIXED )
                    return gone;

                for( const BRAID_EXITS::EXIT& e : m_plan->Exits() )
                {
                    if( e.m_side != BRAID_EXITS::SIDE::END )
                        gone[e.m_net] = e.m_s;
                }

                return gone;
            };

    auto same =
            []( const std::map<int, double>& aA, const std::map<int, double>& aB, double aTolerance )
            {
                if( aA.size() != aB.size() )
                    return false;

                for( const auto& [net, s] : aA )
                {
                    auto it = aB.find( net );

                    if( it == aB.end() || std::abs( it->second - s ) > aTolerance )
                        return false;
                }

                return true;
            };

    int  retries = std::max( 0, peel.m_retries );
    bool settled = false;

    for( int round = 0; round < std::max( 1, peel.m_rounds ) + retries; round++ )
    {
        if( !schedule() )
        {
            m_peelOn = false;
            m_probeGone.clear();
            return;
        }

        // A net leaving before its stage is done, or a stage at the very end: the stages again,
        // first fit, as early as they go
        if( late() && retries > 0 && !m_windows.empty() && !m_stagesFirstFit )
        {
            retries--;
            m_stagesFirstFit = true;
            m_settled = settle( aSpine, aCuts, aLoops );
            continue;
        }

        std::map<int, double> gone = goneNow();

        if( same( gone, m_probeGone, m_step ) )
        {
            settled = true;
            break;
        }

        // Probed narrower, nothing can be found blocked that was not: with nothing blocked
        // past the first exit the full width's probes are the narrower body's
        if( m_probeGone.empty() )
        {
            double first = std::numeric_limits<double>::max();

            for( const auto& [net, at] : gone )
                first = std::min( first, at );

            bool after = false;

            for( const std::vector<SPAN>* spans : { &m_blockedFront, &m_blockedBack } )
            {
                for( const SPAN& span : *spans )
                    after |= span.m_s1 > first;
            }

            if( !after )
            {
                settled = true;
                break;
            }
        }

        // The narrower body probed again: underpasses, stages and spreads follow it, the
        // spreads laid out afresh (what the full width spread for may be gone)
        m_probeGone = std::move( gone );

        if( !m_uniform )
        {
            m_spreads.clear();
            m_spreadBlocked.clear();
        }

        geometry( aSpine );
        flagCuts( aCuts, aLoops );
        m_settled = settle( aSpine, aCuts, aLoops );
    }

    // Exits and probes that would not agree: the body probed at its full width, which is never
    // less than it needs
    if( !settled )
    {
        if( !m_probeGone.empty() )
        {
            m_probeGone.clear();
            geometry( aSpine );
            flagCuts( aCuts, aLoops );
            m_settled = settle( aSpine, aCuts, aLoops );
        }

        if( !schedule() )
        {
            m_peelOn = false;
            return;
        }
    }

    takeExits( aEnd );
}


bool BRAID_BUNDLE::takeExits( const std::vector<PAD_END>& aEnd )
{
    std::vector<EXIT> before = std::move( m_exits );

    m_exits.clear();
    m_exitProblems = m_plan->Problems();

    // A net leaving from inside the bundle, or before its stage is done, would take its peel
    // through the lanes outside it: it is left out at its exit, its copper stopping there
    std::set<int> leftOut;

    for( const BRAID_EXITS::PROBLEM& p : m_exitProblems )
    {
        if( p.m_kind == BRAID_EXITS::PROBLEM_KIND::INSIDE
            || p.m_kind == BRAID_EXITS::PROBLEM_KIND::LATE )
        {
            leftOut.insert( p.m_net );
        }
    }

    for( const BRAID_EXITS::EXIT& e : m_plan->Exits() )
    {
        if( e.m_side == BRAID_EXITS::SIDE::END )
            continue;

        EXIT exit;
        exit.m_net = e.m_net;
        exit.m_side = e.m_side;
        exit.m_s = std::min( e.m_s, m_length );

        // On a curve, at the chord's vertex before: a lane ending between two of a curve's
        // chords would end off its neighbours' chords (on the inside of the turn, behind them)
        if( onArc( m_sp.m_cum, m_sp.m_onArc, exit.m_s ) )
            exit.m_s = m_sp.m_cum[segmentAt( m_sp.m_cum, exit.m_s )];
        exit.m_pref = e.m_pref;
        exit.m_rank = e.m_rank;
        exit.m_drawn = !leftOut.count( e.m_net );

        for( const PAD_END& pad : aEnd )
        {
            if( pad.m_net == e.m_net )
                exit.m_pad = pad.m_pos;
        }

        m_exits.push_back( exit );
    }

    std::stable_sort( m_exits.begin(), m_exits.end(),
                      []( const EXIT& aA, const EXIT& aB )
                      {
                          return std::tie( aA.m_s, aA.m_side, aA.m_rank )
                                 < std::tie( aB.m_s, aB.m_side, aB.m_rank );
                      } );

    if( before.size() != m_exits.size() )
        return true;

    for( size_t i = 0; i < before.size(); i++ )
    {
        if( before[i].m_net != m_exits[i].m_net
            || std::abs( before[i].m_s - m_exits[i].m_s ) > S_EPSILON )
        {
            return true;
        }
    }

    return false;
}


void BRAID_BUNDLE::buildPeels( const std::vector<PAD_END>& aStart, const std::vector<PAD_END>& aEnd )
{
    PHASE_TIMER timer( PH_PEELS );

    if( m_sp.m_tangent.empty() )
        return;

    const int    front = m_params.m_frontLayer;
    const int    back = m_params.m_backLayer;
    const double margin = Width() + 6.0 * ( m_params.m_trackWidth + m_params.m_clearance )
                          + m_params.m_viaDiameter;

    // Each in turn, by where it leaves: the copper of every peel before it is in the runs
    for( EXIT& exit : m_exits )
    {
        RUN* run = nullptr;

        for( RUN& r : m_runs )
        {
            if( r.m_net == exit.m_net )
                run = &r;
        }

        const PAD_END* pad = nullptr;

        for( const PAD_END& end : aEnd )
        {
            if( end.m_net == exit.m_net )
                pad = &end;
        }

        if( !run || !pad )
            continue;

        exit.m_lane = run->m_bodyEnd;
        exit.m_layer = run->m_bodyEndsDown ? back : front;
        exit.m_how = FAN_HOW::NONE;
        run->m_endFan = FAN_HOW::NONE;

        if( !exit.m_drawn )
        {
            m_fanGaps.push_back( { exit.m_net, true, exit.m_lane, pad->m_pos, true } );
            continue;
        }

        // The peel leaves its lane along it, the spine's way there, and turns out to its pad
        const int      seg = segmentAt( m_sp.m_cum, exit.m_s );
        const VECTOR2D way = m_sp.m_tangent[seg];
        const VECTOR2D outward = m_sp.m_normal[seg]
                                 * ( exit.m_side == BRAID_EXITS::SIDE::LEFT ? -1.0 : 1.0 );
        BOX2I          region( exit.m_lane );

        region.Merge( pad->m_pos );
        region.Inflate( KiROUND( margin ) );

        // A fan of one net from aFrom, leaving along aOut, seeing everything of the other nets
        // near it: bodies, fans and the peels before it
        // The fans from a lead do not walk: one walk a peel, from its lane, is the budget
        PARAMS noWalk = m_params;
        noWalk.m_fan.m_walk = false;

        auto fanFrom =
                [&]( const VECTOR2D& aFrom, const VECTOR2D& aOut, bool aWalk )
                {
                    auto fan = std::make_unique<BRAID_FAN>( aWalk ? m_params : noWalk, aFrom, aOut );

                    fan->SetReach( 2.0 * fanReach() );
                    fan->SetRegion( region );

                    for( const std::vector<PAD_END>* list : { &aStart, &aEnd } )
                    {
                        for( const PAD_END& p : *list )
                            fan->AddPad( p );
                    }

                    for( const RUN& other : m_runs )
                    {
                        size_t body = 0;

                        for( const PIECE& piece : other.m_pieces )
                        {
                            const size_t index = body;

                            if( piece.m_kind == PIECE_KIND::TRACK && !piece.m_fan )
                                body++;

                            // The net's own vias too: a hop's via keeps its hole off theirs
                            if( piece.m_kind == PIECE_KIND::VIA )
                            {
                                if( region.Contains( piece.m_pos ) )
                                    fan->AddCopper( { other.m_net, -1, SEG( piece.m_pos, piece.m_pos ) } );

                                continue;
                            }

                            if( other.m_net == exit.m_net )
                                continue;

                            for( const auto& [seg, bow] : trackCopper( other, piece, index, region ) )
                                fan->AddCopper( { other.m_net, piece.m_layer, seg, bow } );
                        }
                    }

                    return fan;
                };

        BRAID_FAN::NET_END net;
        net.m_net = exit.m_net;
        net.m_lane = exit.m_lane;
        net.m_layer = exit.m_layer;
        net.m_pad = *pad;

        std::unique_ptr<BRAID_FAN>     fan = fanFrom( VECTOR2D( exit.m_lane ), way, true );
        std::vector<BRAID_FAN::RESULT> results = fan->Build( { net } );

        m_fanProbes += fan->Probes();
        m_probes += fan->Probes();

        // No clean way from the lane itself (a hop's via has no room beside the lanes): from a
        // lead turning out of the bundle first, smooth from the lane, then the fan from there
        const double radius = std::max( 1.0, m_params.m_peel.m_leadRadii )
                              * BRAID_FAN::MinRadius( m_params );

        // One lead, the gentlest that comes clean, and only to a pad within a fan's reach: a
        // pad further off is a long way across the board, as for the fans
        bool led = false;
        const bool near = ( VECTOR2D( pad->m_pos ) - VECTOR2D( exit.m_lane ) ).EuclideanNorm()
                          <= 2.0 * fanReach();

        for( double degrees : m_params.m_peel.m_leadAngles )
        {
            if( led || !near || ( !results.empty() && results[0].m_how != FAN_HOW::NONE ) )
                break;

            const double theta = std::clamp( degrees, 1.0, 120.0 ) * M_PI / 180.0;
            const int    steps = std::max( 1, (int) std::ceil( theta / m_params.m_fan.ChordAngle( radius )
                                                               - 1e-6 ) );
            const VECTOR2D centre = VECTOR2D( exit.m_lane ) + outward * radius;

            std::vector<VECTOR2I> pts = { exit.m_lane };

            for( int k = 1; k <= steps; k++ )
            {
                const double phi = theta * k / steps;

                pts.push_back( toGrid( centre - outward * ( radius * std::cos( phi ) )
                                       + way * ( radius * std::sin( phi ) ) ) );
            }

            PIECE lead;
            lead.m_kind = PIECE_KIND::TRACK;
            lead.m_layer = exit.m_layer;
            lead.m_fan = true;
            lead.m_line = chainOf( simplify( pts ) );

            if( lead.m_line.PointCount() < 2 || !fan->Clear( { lead }, exit.m_net ) )
                continue;

            led = true;

            const VECTOR2D             end( lead.m_line.CLastPoint() );
            const VECTOR2D             out = way * std::cos( theta ) + outward * std::sin( theta );
            std::unique_ptr<BRAID_FAN> after = fanFrom( end, out, false );
            BRAID_FAN::NET_END         from = net;

            from.m_lane = lead.m_line.CLastPoint();

            std::vector<BRAID_FAN::RESULT> fromLead = after->Build( { from } );

            m_fanProbes += after->Probes();
            m_probes += after->Probes();

            if( fromLead.empty() || fromLead[0].m_how == FAN_HOW::NONE || fromLead[0].m_pieces.empty() )
                continue;

            // The lead and the fan's first track are one track when on one layer
            std::vector<PIECE> pieces = fromLead[0].m_pieces;

            if( pieces.front().m_kind == PIECE_KIND::TRACK && pieces.front().m_layer == lead.m_layer )
            {
                SHAPE_LINE_CHAIN joined = lead.m_line;

                for( int k = 1; k < pieces.front().m_line.PointCount(); k++ )
                    joined.Append( pieces.front().m_line.CPoint( k ) );

                std::vector<VECTOR2I> all;

                for( int k = 0; k < joined.PointCount(); k++ )
                    all.push_back( joined.CPoint( k ) );

                pieces.front().m_line = chainOf( simplify( all ) );
            }
            else
            {
                pieces.insert( pieces.begin(), lead );
            }

            fromLead[0].m_pieces = std::move( pieces );
            fromLead[0].m_how = fromLead[0].m_how == FAN_HOW::STRAIGHT ? FAN_HOW::SHAPED
                                                                       : fromLead[0].m_how;
            results = std::move( fromLead );
        }

        if( results.empty() || results[0].m_how == FAN_HOW::NONE )
        {
            m_fanGaps.push_back( { exit.m_net, true, exit.m_lane, pad->m_pos, true } );
            continue;
        }

        FAN_HOW how = results[0].m_how;
        bool    via = false;

        for( const PIECE& piece : results[0].m_pieces )
            via |= piece.m_kind == PIECE_KIND::VIA;

        // Leaving on the back layer and staying there to a pad on it: down the whole way
        if( exit.m_layer == back && !via && how != FAN_HOW::HOP )
            how = FAN_HOW::DOWN;

        exit.m_how = how;
        run->m_endFan = how;
        run->m_pieces.insert( run->m_pieces.end(), results[0].m_pieces.begin(),
                              results[0].m_pieces.end() );
    }
}

} // namespace PNS
