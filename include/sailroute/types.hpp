#pragma once

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace sailroute {

/// UTC system-clock time at whole-second precision.
using TimePoint = std::chrono::sys_seconds;

/// Canonical latitude/longitude coordinates in degrees.
struct Coordinate {
    double latitude_degrees{};
    double longitude_degrees{};
};

/// Eastward and northward wind-vector components in metres per second.
struct Wind {
    double east_mps{};
    double north_mps{};

    [[nodiscard]] double speed_knots() const noexcept;
    [[nodiscard]] double direction_from_degrees() const noexcept;
};

/// One departure-relative tier in a variable routing step schedule.
struct RoutingInterval {
    std::chrono::minutes interval{};
    std::optional<std::chrono::minutes> until_elapsed;
};

/// Controls alpha-shape construction for display contours.
struct DisplayContourOptions {
    // When omitted, the builder derives a deterministic scale from the
    // triangulation's median circumradius.
    std::optional<double> alpha_nautical_miles;
};

/// Controls destination-facing isochrone front construction for display.
enum class DestinationFrontSegmentPolicy {
    provisional_component,
    all_meaningful_components,
};

/// Selects the candidate population and topology rules used for progress fronts.
enum class DestinationFrontMode {
    /// v0.3 behavior: build one principal component from retained frontier nodes.
    retained_frontier,
    /// Build from all eligible pre-prune candidates and preserve the route anchor.
    eligible_pre_prune,
};

struct DestinationFrontOptions {
    // Angular extent on each side of the centroid-to-destination bearing.
    double half_angle_degrees{90.0};
    DestinationFrontSegmentPolicy segment_policy{
        DestinationFrontSegmentPolicy::provisional_component};
    std::size_t minimum_secondary_segment_points{3U};
    DestinationFrontMode mode{DestinationFrontMode::retained_frontier};
};

/// References one contiguous component in a flattened display contour.
struct DisplayContourSegment {
    // Identifies a contiguous range in DisplayContours::points or
    // DisplayContourView::points.
    std::size_t point_offset{};
    std::size_t point_count{};
    // Closed segments implicitly connect their final point to their first.
    bool closed{};
};

/// Owning flattened contour coordinates and their component ranges.
struct DisplayContours {
    std::vector<Coordinate> points;
    std::vector<DisplayContourSegment> segments;
};

/// Non-owning contour data valid for the enclosing callback invocation.
struct DisplayContourView {
    std::span<const Coordinate> points;
    std::span<const DisplayContourSegment> segments;
};

// A contiguous segment of the destination-facing isochrone front. Points are
// ordered port-to-starboard (left to right relative to the destination bearing).
// Segments are open (not closed); the first and last point are not implicitly
// connected.
struct IsochroneFrontSegment {
    std::size_t point_offset{};
    std::size_t point_count{};
};

// Owning result produced by build_destination_front.
struct IsochroneFront {
    std::vector<Coordinate> points;
    std::vector<IsochroneFrontSegment> segments;
};

// Span-based, callback-lifetime view of a destination front delivered via
// RoutingProgressView. Spans are valid only for the synchronous callback
// invocation; copy before retaining or crossing threads.
struct IsochroneFrontView {
    std::span<const Coordinate> points;
    std::span<const IsochroneFrontSegment> segments;
};

/// Bit flags selecting data populated in RoutingProgressView.
enum class RoutingProgressPayload : std::uint8_t {
    none = 0U,
    retained_points = 1U << 0U,
    provisional_route = 1U << 1U,
    display_contours = 1U << 2U,
    destination_front = 1U << 3U,
    search_points = 1U << 4U,
};

constexpr RoutingProgressPayload operator|(
    RoutingProgressPayload left,
    RoutingProgressPayload right) noexcept {
    return static_cast<RoutingProgressPayload>(
        static_cast<std::uint8_t>(left) |
        static_cast<std::uint8_t>(right));
}

constexpr RoutingProgressPayload operator&(
    RoutingProgressPayload left,
    RoutingProgressPayload right) noexcept {
    return static_cast<RoutingProgressPayload>(
        static_cast<std::uint8_t>(left) &
        static_cast<std::uint8_t>(right));
}

[[nodiscard]] constexpr bool has_payload(
    RoutingProgressPayload payloads,
    RoutingProgressPayload payload) noexcept {
    return (payloads & payload) != RoutingProgressPayload::none;
}

/// Controls view callback cadence, payloads, and contour construction.
struct RoutingProgressOptions {
    // Deliver one callback for every Nth retained frontier.
    std::size_t every_n_steps{1U};
    RoutingProgressPayload payload{
        RoutingProgressPayload::retained_points |
        RoutingProgressPayload::provisional_route};
    DisplayContourOptions display_contours;
    DestinationFrontOptions destination_front;
};

/// Routing engine selected for one optimization request.
enum class RoutingSolver {
    isochrone_beam,
    time_dependent_lattice,
};

/// Label ordering used by the time-dependent lattice solver.
enum class LatticeSearchAlgorithm {
    a_star,
    dijkstra,
};

/// Resolution, temporal state, refinement, and progress controls for Stage 2.
struct LatticeRoutingOptions {
    std::size_t subdivision_level{4U};
    /// VMG/holding action cadence; arrival labels retain whole-second time.
    std::chrono::minutes time_bucket{30};
    std::size_t refinement_levels{1U};
    double corridor_width_nautical_miles{450.0};
    std::size_t corridor_widening_retries{2U};
    std::size_t progress_every_n_expansions{250U};
    LatticeSearchAlgorithm search_algorithm{LatticeSearchAlgorithm::a_star};
};

/// Explains how a route's effective departure time was selected.
enum class DepartureSource {
    explicit_time,
    current_time,
    forecast_start_fallback,
};

/// Identity and attribution for one environmental provider, model, or dataset.
struct ProviderMetadata {
    /// Stable implementation name, for example `uniform_current_field`.
    std::string name;
    /// Human-readable attribution of the underlying data or formula.
    std::string source;
    /// Dataset or model revision, free-form but stable for a given input.
    std::string revision;
};

/// What to do when a configured environmental provider has no usable sample.
///
/// Missing safety-relevant data is never silently reinterpreted as zero
/// current, calm sea, or open water.
enum class MissingDataPolicy {
    /// Fail the whole optimization with an explicit error.
    fail_route,
    /// Drop the affected transition, as if it were infeasible.
    reject_transition,
};

/// Whether touching an exclusion zone's boundary counts as entering it.
enum class ExclusionBoundaryPolicy {
    /// Contact with the boundary is a violation. This is the safe default.
    boundary_excluded,
    /// Only the strict interior is a violation.
    boundary_allowed,
};

/// Where along a transition the environment is sampled.
enum class EnvironmentSampling {
    /// One sample at the segment start, held for the whole transition.
    segment_start,
    /// A second sample at the midpoint of the provisional segment, matching
    /// what `WindSampling::midpoint` does for wind.
    midpoint,
};

/// Optional per-point audit of the environment applied to reach a route point.
///
/// Present only when current or wave data was applied. It records what the route
/// point's own fields cannot: `RoutePoint::heading_degrees` and
/// `RoutePoint::boat_speed_knots` stay water-relative, so the ground track is
/// only recoverable from the values below.
struct RoutePointEnvironment {
    /// Speed made good over the ground on the segment ending at this point.
    double speed_over_ground_knots{};
    /// Ground course of that segment, degrees true.
    double course_over_ground_degrees{};
    /// Current applied when translating water velocity into ground velocity.
    double current_east_knots{};
    double current_north_knots{};
    /// Flat-water polar speed before any sea-state derating, knots.
    double flat_water_speed_knots{};
    /// Sea state applied by the performance model.
    double significant_wave_height_metres{};
    double wave_period_seconds{};
    /// Angle between the water-frame heading and the direction the waves
    /// travel toward: 0 is a following sea and 180 a head sea.
    double relative_wave_angle_degrees{};
    /// Identify which optional components supplied the values above.
    bool current_applied{};
    bool wave_applied{};
    /// Wind relative to water, used by the polar when current is configured.
    double polar_wind_speed_knots{};
    double polar_wind_direction_degrees{};
};

/// One timestamped point in a selected or provisional route.
///
/// `heading_degrees` and `boat_speed_knots` are water-relative even when a
/// current provider is configured; `environment` carries the corresponding
/// ground motion. Wind fields identify the applied sailing sample (which can
/// be at the midpoint), not a fresh observation at the arrival coordinate.
struct RoutePoint {
    Coordinate position;
    TimePoint time;
    double heading_degrees{};
    double boat_speed_knots{};
    double true_wind_speed_knots{};
    double true_wind_direction_degrees{};
    double cumulative_distance_nautical_miles{};
    std::optional<RoutePointEnvironment> environment;
};

/// Callback-scoped parent and candidate pair for eligibility decisions.
struct RouteSegmentView {
    const RoutePoint& parent;
    const RoutePoint& candidate;
};

using RouteSegmentEligibilityCallback =
    std::function<bool(const RouteSegmentView&)>;

/// Indicates whether a successful result reached the requested destination.
enum class RouteCompletion {
    destination_reached = 0,
    forecast_exhausted = 1,
    duration_exhausted = 2,
};

/// Time deducted from a step when a candidate heading changes tack or gybe.
///
/// A sailboat loses time and distance through every tack and gybe, but an
/// isochrone search has no memory of which board a node is on, so it will
/// happily zigzag for free and report an arrival no real boat can match. When
/// any penalty is non-zero the search tracks the board each node is sailing and
/// charges these costs, and pruning keeps the best candidate on each board so a
/// marginally-closer wrong-tack candidate no longer displaces a faster one.
///
/// All penalties default to zero, which reproduces the unpenalised search.
struct ManeuverPenalties {
    std::chrono::seconds tack_penalty{0};
    std::chrono::seconds gybe_penalty{0};
    /// A true wind angle at or above this counts as downwind, so a board change
    /// is a gybe. At smaller angles a board change is charged as a tack.
    double downwind_true_wind_angle_degrees{150.0};

    [[nodiscard]] bool active() const noexcept {
        return tack_penalty > std::chrono::seconds::zero() ||
            gybe_penalty > std::chrono::seconds::zero();
    }
};

/// Extra headings evaluated per node beyond the fixed heading grid.
enum class HeadingAugmentation {
    /// Only multiples of `heading_step_degrees`, measured from 0 degrees true.
    none,
    /// Also the great-circle bearing to the destination.
    destination_bearing,
    /// Also the headings that maximise upwind and downwind velocity made good.
    velocity_made_good,
    /// Both of the above.
    destination_bearing_and_velocity_made_good,
};

/// Where along a step the wind used to advance a candidate is sampled.
enum class WindSampling {
    /// One sample at the segment start, held for the whole step.
    segment_start,
    /// A second sample at the midpoint of a provisional segment, which raises
    /// the integration from first to second order.
    midpoint,
};

/// How boat speed is interpolated between the polar's true wind angle rows.
enum class PolarAngleInterpolation {
    /// Straight lines between rows.
    linear,
    /// Monotone cubic (PCHIP) through the rows, which resolves the polar's
    /// peaks without the overshoot an unconstrained spline would introduce.
    monotone_cubic,
};

/// What to do when the true wind speed exceeds the polar's last column.
enum class AbovePolarRangePolicy {
    /// Hold the polar's highest tabulated wind speed.
    clamp,
    /// Treat the vessel as unable to sail, which removes the candidate.
    no_speed,
};

/// Which candidates a pruning pass keeps as the frontier advances.
enum class PruningStrategy {
    /// Grid buckets in destination-relative east/north nautical miles.
    destination_distance_grid,
    /// Sectors of bearing from the destination, which stay proportional to
    /// range and so preserve wide-angle diversity further out.
    bearing_sectors,
};

class CoastalTopology;
enum class CoastalPruningMode { off, conservative };
enum class CoastalBoundStatus { available, unavailable, disabled };
struct CoastalRemainingBound {
    double optimistic_seconds{};
    CoastalBoundStatus status{CoastalBoundStatus::unavailable};
    std::string reason;
    std::optional<double> speed_upper_knots;
};

/// Hold a water-relative heading for a bounded duration; maneuver time is
/// included in that duration. Arrival may terminate the action early.
struct SailingAction {
    double heading_degrees{};
    std::chrono::seconds duration{};
};

struct CoastalPruningOptions {
    CoastalPruningMode mode{CoastalPruningMode::off};
    std::shared_ptr<const CoastalTopology> topology;
    std::string source_identity;
    std::string domain_identity;
    double clearance_nautical_miles{};
    /// Empty proposes one destination-bearing action; failure is normal.
    std::vector<SailingAction> seed_actions;
    std::size_t maximum_seed_transitions{512U};
    /// Optional thread-safe cancellation probe, including seed validation.
    std::function<bool()> cancelled;
};

struct CoastalPruningDiagnostics {
    CoastalPruningMode requested{CoastalPruningMode::off};
    CoastalPruningMode effective{CoastalPruningMode::off};
    std::string source_identity;
    std::string domain_identity;
    std::string bound_status;
    std::string seed_status;
    std::optional<double> speed_upper_knots;
    std::optional<TimePoint> incumbent_arrival;
    std::size_t parent_expansions_skipped{};
    std::size_t candidates_disconnected{};
    std::size_t candidates_horizon{};
    std::size_t candidates_incumbent{};
    std::size_t bound_unavailable{};
    std::size_t seed_transition_evaluations{};
    std::size_t topology_work{};
    std::size_t topology_caps{};
    double topology_numerical_margin_nautical_miles{};
    double clearance_nautical_miles{};
    Coordinate topology_domain_southwest{-90.0, -180.0};
    Coordinate topology_domain_northeast{90.0, 180.0};
    bool topology_domain_global_longitude{true};
    std::string polygon_edge_model;
    std::size_t maximum_seed_transitions{};
    bool topology_limited{};
};

/// Search resolution, pruning, concurrency, progress, and eligibility controls.
struct RoutingOptions {
    std::chrono::minutes time_step{30};
    double heading_step_degrees{10.0};
    double arrival_radius_nautical_miles{0.1};
    double spatial_bucket_nautical_miles{2.0};
    std::size_t max_nodes_per_bucket{10};
    std::size_t worker_count{0};
    std::chrono::hours maximum_route_duration{240};
    double minimum_boat_speed_knots{0.05};
    bool capture_isochrones{false};
    bool use_routing_intervals{true};
    std::vector<RoutingInterval> routing_intervals{
        {std::chrono::minutes{30}, std::chrono::minutes{240}},
        {std::chrono::minutes{60}, std::chrono::minutes{1'440}},
        {std::chrono::minutes{180}, std::nullopt},
    };
    RoutingProgressOptions progress;

    // Cruising accuracy defaults; see the 0.6 migration notes for changes.
    ManeuverPenalties maneuver;
    HeadingAugmentation heading_augmentation{
        HeadingAugmentation::destination_bearing_and_velocity_made_good};
    WindSampling wind_sampling{WindSampling::midpoint};
    /// Skips midpoint sampling for steps shorter than this, where the extra
    /// interpolation buys little. Zero applies it to every step.
    std::chrono::minutes midpoint_wind_sampling_threshold{0};
    PolarAngleInterpolation polar_angle_interpolation{
        PolarAngleInterpolation::linear};
    /// Wind speed above which the vessel is treated as unable to sail, modelling
    /// a storm limit the polar itself does not express. Unset imposes no limit.
    std::optional<double> maximum_true_wind_speed_knots;
    AbovePolarRangePolicy above_polar_range{AbovePolarRangePolicy::no_speed};
    PruningStrategy pruning_strategy{PruningStrategy::destination_distance_grid};
    /// Angular width of a bearing sector, used only by `bearing_sectors`.
    double pruning_sector_degrees{2.0};

    // Empty accepts every segment without invocation. Otherwise called
    // synchronously before retention; true accepts and false rejects.
    // The view is valid only for the callback.
    RouteSegmentEligibilityCallback segment_eligibility;

    // Stage 2 controls are trailing so positional initializers written against
    // the pre-Stage-2 aggregate keep their original field mapping.
    RoutingSolver solver{RoutingSolver::isochrone_beam};
    LatticeRoutingOptions lattice;

    /// Maximum physical integration interval, independent of lattice edge size.
    std::chrono::minutes maximum_integration_step{15};
    double boat_speed_factor{1.0};
    /// Explicitly authorizes stationary holding; absent means no wait actions.
    RouteSegmentEligibilityCallback holding_eligibility;
    /// Hard search limits; exhaustion is reported as an error, never an optimum.
    std::size_t maximum_generated_candidates{5'000'000U};
    std::size_t maximum_retained_nodes{500'000U};
    /// Preserve separated positions as well as headings within a beam bucket.
    bool strategic_retention{true};
    CoastalPruningOptions coastal_pruning;
};

enum class RoutingQuality { fast, balanced, high };

/// Presets change search breadth, not the physical or safety contracts.
[[nodiscard]] RoutingOptions routing_options_for_quality(RoutingQuality quality);

/// Start, destination, optional departure, and routing configuration.
struct RouteRequest {
    Coordinate start;
    Coordinate destination;
    std::optional<TimePoint> departure_time;
    RoutingOptions options;
};

/// Cumulative search-work counters.
struct RouteDiagnostics {
    std::size_t expanded_nodes{};
    std::size_t generated_candidates{};
    std::size_t retained_candidates{};
    std::size_t time_steps{};
    std::size_t eligibility_evaluations{};
    std::size_t pruned_candidates{};
    std::size_t future_probe_misses{};
    std::optional<CoastalPruningDiagnostics> coastal_pruning;
};

/// Cumulative environmental sampling, evaluation, and rejection counters.
///
/// Present only when a Stage 3 environment was configured. Counters are sums,
/// so they are identical for any worker count or provider input order.
struct EnvironmentDiagnostics {
    std::size_t current_samples{};
    std::size_t current_rejections{};
    std::size_t wave_samples{};
    std::size_t wave_rejections{};
    std::size_t sea_state_evaluations{};
    std::size_t land_checks{};
    std::size_t land_distance_queries{};
    std::size_t land_rejections{};
    std::size_t exclusion_checks{};
    std::size_t exclusion_geometry_tests{};
    std::size_t exclusion_rejections{};
};

/// Which environmental sources, models, and policies a route actually applied.
///
/// Present only when a Stage 3 environment was configured.
struct RouteEnvironmentMetadata {
    std::optional<ProviderMetadata> current_provider;
    std::optional<ProviderMetadata> wave_provider;
    std::optional<ProviderMetadata> sea_state_model;
    std::optional<ProviderMetadata> landmask;
    std::optional<ProviderMetadata> exclusions;
    MissingDataPolicy current_policy{MissingDataPolicy::fail_route};
    MissingDataPolicy wave_policy{MissingDataPolicy::fail_route};
    MissingDataPolicy land_policy{MissingDataPolicy::fail_route};
    EnvironmentSampling sampling{EnvironmentSampling::segment_start};
    /// Landmask node spacing, interpolation error bound, and configured
    /// clearance, all nautical miles. Zero when no landmask is configured.
    double land_resolution_nautical_miles{};
    double land_interpolation_error_nautical_miles{};
    double land_clearance_nautical_miles{};
    ExclusionBoundaryPolicy exclusion_boundary_policy{
        ExclusionBoundaryPolicy::boundary_excluded};
    std::size_t exclusion_zone_count{};
    /// Highest revision across the configured zones, zero when unconfigured.
    std::uint64_t exclusion_revision{};
};

/// Why the accepted coarse incumbent was retained after refinement.
enum class LatticeRefinementFallbackReason {
    none,
    disconnected,
    regressed,
    retry_exhausted,
};

/// Lattice-only search and refinement work. Absent for the isochrone solver.
struct LatticeRouteDiagnostics {
    std::size_t settled_labels{};
    std::size_t queued_labels{};
    std::size_t relaxed_labels{};
    std::size_t wait_transitions{};
    std::size_t refinement_runs{};
    std::size_t accepted_refinements{};
    std::size_t subdivision_level{};
    bool refinement_fallback{};
    std::size_t re_relaxed_labels{};
    std::size_t stale_queue_entries{};
    std::size_t active_cells{};
    std::size_t active_faces{};
    double accepted_corridor_width_nautical_miles{};
    std::size_t disconnected_refinements{};
    std::size_t regressed_refinements{};
    LatticeRefinementFallbackReason fallback_reason{
        LatticeRefinementFallbackReason::none};
};

/// Lattice-only callback counters for the currently active search pass.
struct LatticeSearchProgress {
    std::size_t settled_labels{};
    std::size_t queued_labels{};
    std::size_t relaxed_labels{};
    std::size_t refinement_index{};
    std::size_t subdivision_level{};
};

/// One retained search frontier at a completed routing time step.
struct Isochrone {
    TimePoint time;
    std::vector<Coordinate> points;
};

/// Owning progress snapshot used by Router::optimize callbacks.
struct RoutingProgress {
    Isochrone isochrone;
    std::vector<RoutePoint> provisional_route;
    IsochroneFront destination_front;
    RouteDiagnostics diagnostics;
    RoutingSolver solver{RoutingSolver::isochrone_beam};
    std::vector<Coordinate> search_points;
    LatticeSearchProgress search;
    /// True only for conservative mode: destination_front uses post-proof,
    /// post-beam retained nodes, never eligible pre-prune candidates.
    bool post_proof_retained_front{};
};

/// Callback-scoped progress data used by Router::optimize_view.
struct RoutingProgressView {
    TimePoint time;
    std::span<const Coordinate> retained_points;
    std::span<const RoutePoint> provisional_route;
    DisplayContourView display_contours;
    IsochroneFrontView destination_front;
    RouteDiagnostics diagnostics;
    RoutingSolver solver{RoutingSolver::isochrone_beam};
    std::span<const Coordinate> search_points;
    LatticeSearchProgress search;
    bool post_proof_retained_front{};
};

struct RouteRunMetadata {
    Coordinate requested_destination;
    double arrival_radius_nautical_miles{};
    double remaining_distance_nautical_miles{};
    double boat_speed_factor{1.0};
    double heading_step_degrees{};
    double spatial_bucket_nautical_miles{};
    std::chrono::minutes maximum_integration_step{};
    TimePoint forecast_initialization;
    TimePoint forecast_first_valid;
    TimePoint forecast_last_valid;
    RoutingSolver solver{RoutingSolver::isochrone_beam};
    bool strategic_retention{};
    bool land_avoidance{};
    std::vector<std::string> warnings;
    WindSampling wind_sampling{WindSampling::segment_start};
    std::optional<double> maximum_forecast_wind_speed_knots{};
    AbovePolarRangePolicy above_polar_range{AbovePolarRangePolicy::no_speed};
    ManeuverPenalties maneuver{};
};

/// Successful complete or partial routing output.
struct RouteResult {
    TimePoint departure_time;
    // For partial results, this is the time of the final supported point.
    TimePoint arrival_time;
    DepartureSource departure_source;
    std::string forecast_source;
    std::string polar_source;
    std::vector<RoutePoint> points;
    std::vector<Isochrone> isochrones;
    RouteDiagnostics diagnostics;
    RouteCompletion completion{RouteCompletion::destination_reached};
    std::optional<LatticeRouteDiagnostics> lattice_diagnostics;
    /// Present only when a Stage 3 environment was configured.
    std::optional<EnvironmentDiagnostics> environment_diagnostics;
    std::optional<RouteEnvironmentMetadata> environment;
    std::optional<RouteRunMetadata> run;
    /// Seed control proposal; seed_status says whether validation completed.
    /// Preserved for validated seeds even when main search improves the result.
    std::vector<SailingAction> coastal_seed_actions;
};

/// Checks coordinate finiteness and canonical latitude/longitude bounds.
[[nodiscard]] bool is_valid(Coordinate coordinate) noexcept;
/// Returns the stable snake_case name of a departure source.
std::string_view to_string(DepartureSource source) noexcept;
/// Returns the stable snake_case name of a completion state.
std::string_view to_string(RouteCompletion completion) noexcept;
/// Returns the stable snake_case name of a routing solver.
std::string_view to_string(RoutingSolver solver) noexcept;
/// Returns the stable snake_case name of a missing-data policy.
std::string_view to_string(MissingDataPolicy policy) noexcept;
/// Returns the stable snake_case name of an exclusion boundary policy.
std::string_view to_string(ExclusionBoundaryPolicy policy) noexcept;
/// Returns the stable snake_case name of an environment sampling mode.
std::string_view to_string(EnvironmentSampling sampling) noexcept;

}  // namespace sailroute
