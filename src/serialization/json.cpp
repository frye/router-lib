#include "sailroute/serialization.hpp"

#include "sailroute/time.hpp"
#include "serialization/numeric_encoding.hpp"
#include "serialization/text_encoding.hpp"

#include <cmath>
#include <optional>
#include <string>
#include <string_view>

namespace sailroute {
namespace {

std::string_view fallback_reason_name(
    LatticeRefinementFallbackReason reason) noexcept {
    switch (reason) {
        case LatticeRefinementFallbackReason::none:
            return "none";
        case LatticeRefinementFallbackReason::disconnected:
            return "disconnected";
        case LatticeRefinementFallbackReason::regressed:
            return "regressed";
        case LatticeRefinementFallbackReason::retry_exhausted:
            return "retry_exhausted";
    }
    return "none";
}

void append_coordinate(std::string& output, Coordinate coordinate) {
    output.append("{\"latitude\":");
    serialization_detail::append_number(output, coordinate.latitude_degrees);
    output.append(",\"longitude\":");
    serialization_detail::append_number(output, coordinate.longitude_degrees);
    output.push_back('}');
}

Error invalid_numeric_value(std::string_view field) {
    return Error{
        ErrorCode::output_error,
        "cannot serialize non-finite route value: " + std::string{field}};
}

Error invalid_coordinate_range(
    std::string_view field,
    std::string_view range) {
    return Error{
        ErrorCode::output_error,
        "cannot serialize route coordinate outside " + std::string{range} +
            ": " + std::string{field}};
}

Result<std::string> validate_environment_numbers(const RoutePoint& point) {
    if (!point.environment.has_value()) {
        return std::string{};
    }
    const RoutePointEnvironment& environment = *point.environment;
    if (!std::isfinite(environment.speed_over_ground_knots)) {
        return invalid_numeric_value("speed_over_ground_knots");
    }
    if (!std::isfinite(environment.course_over_ground_degrees)) {
        return invalid_numeric_value("course_over_ground_degrees");
    }
    if (environment.current_applied) {
        if (!std::isfinite(environment.polar_wind_speed_knots) ||
            !std::isfinite(environment.polar_wind_direction_degrees)) {
            return invalid_numeric_value("polar_wind");
        }
        if (!std::isfinite(environment.current_east_knots)) {
            return invalid_numeric_value("current_east_knots");
        }
        if (!std::isfinite(environment.current_north_knots)) {
            return invalid_numeric_value("current_north_knots");
        }
    }
    if (!std::isfinite(environment.flat_water_speed_knots)) {
        return invalid_numeric_value("flat_water_speed_knots");
    }
    if (environment.wave_applied) {
        if (!std::isfinite(environment.significant_wave_height_metres)) {
            return invalid_numeric_value("significant_wave_height_metres");
        }
        if (!std::isfinite(environment.wave_period_seconds)) {
            return invalid_numeric_value("wave_period_seconds");
        }
        if (!std::isfinite(environment.relative_wave_angle_degrees)) {
            return invalid_numeric_value("relative_wave_angle_degrees");
        }
    }
    return std::string{};
}

void append_provider(
    std::string& output,
    std::string_view key,
    const std::optional<ProviderMetadata>& provider) {
    output.push_back(',');
    serialization_detail::append_json_string(output, key);
    output.push_back(':');
    if (!provider.has_value()) {
        output.append("null");
        return;
    }
    output.append("{\"name\":");
    serialization_detail::append_json_string(output, provider->name);
    output.append(",\"source\":");
    serialization_detail::append_json_string(output, provider->source);
    output.append(",\"revision\":");
    serialization_detail::append_json_string(output, provider->revision);
    output.push_back('}');
}

Result<std::string> validate_route_numbers(const RouteResult& route) {
    if (route.diagnostics.coastal_pruning) {
        const auto& audit = *route.diagnostics.coastal_pruning;
        if ((audit.speed_upper_knots && (!std::isfinite(*audit.speed_upper_knots) || *audit.speed_upper_knots <= 0.0)) ||
            !std::isfinite(audit.topology_numerical_margin_nautical_miles) ||
            !std::isfinite(audit.clearance_nautical_miles) ||
            !is_valid(audit.topology_domain_southwest) || !is_valid(audit.topology_domain_northeast))
            return invalid_numeric_value("coastal_pruning");
        for (const auto& action : route.coastal_seed_actions)
            if (!std::isfinite(action.heading_degrees) || action.duration <= std::chrono::seconds::zero())
                return invalid_numeric_value("coastal_seed_action");
    }
    if (route.lattice_diagnostics.has_value() &&
        !std::isfinite(
            route.lattice_diagnostics
                ->accepted_corridor_width_nautical_miles)) {
        return invalid_numeric_value(
            "accepted_corridor_width_nautical_miles");
    }
    for (const RoutePoint& point : route.points) {
        if (!std::isfinite(point.position.latitude_degrees)) {
            return invalid_numeric_value("latitude");
        }
        if (point.position.latitude_degrees < -90.0 ||
            point.position.latitude_degrees > 90.0) {
            return invalid_coordinate_range("latitude", "[-90, 90]");
        }
        if (!std::isfinite(point.position.longitude_degrees)) {
            return invalid_numeric_value("longitude");
        }
        if (point.position.longitude_degrees < -180.0 ||
            point.position.longitude_degrees > 180.0) {
            return invalid_coordinate_range("longitude", "[-180, 180]");
        }
        if (!std::isfinite(point.heading_degrees)) {
            return invalid_numeric_value("heading_degrees");
        }
        if (!std::isfinite(point.boat_speed_knots)) {
            return invalid_numeric_value("boat_speed_knots");
        }
        if (!std::isfinite(point.true_wind_speed_knots)) {
            return invalid_numeric_value("true_wind_speed_knots");
        }
        if (!std::isfinite(point.true_wind_direction_degrees)) {
            return invalid_numeric_value("true_wind_direction_degrees");
        }
        if (!std::isfinite(point.cumulative_distance_nautical_miles)) {
            return invalid_numeric_value("cumulative_distance_nautical_miles");
        }
        const Result<std::string> environment =
            validate_environment_numbers(point);
        if (!environment) {
            return environment.error();
        }
    }
    if (route.environment.has_value() &&
        route.environment->landmask.has_value()) {
        const RouteEnvironmentMetadata& environment = *route.environment;
        if (!std::isfinite(environment.land_resolution_nautical_miles)) {
            return invalid_numeric_value("land_resolution_nautical_miles");
        }
        if (!std::isfinite(
                environment.land_interpolation_error_nautical_miles)) {
            return invalid_numeric_value(
                "land_interpolation_error_nautical_miles");
        }
        if (!std::isfinite(environment.land_clearance_nautical_miles)) {
            return invalid_numeric_value("land_clearance_nautical_miles");
        }
    }
    if (route.run) {
        const auto& run = *route.run;
        if (!is_valid(run.requested_destination) ||
            !std::isfinite(run.arrival_radius_nautical_miles) ||
            !std::isfinite(run.remaining_distance_nautical_miles) ||
            !std::isfinite(run.boat_speed_factor) ||
            !std::isfinite(run.heading_step_degrees) ||
            !std::isfinite(run.spatial_bucket_nautical_miles) ||
            (run.maximum_forecast_wind_speed_knots &&
             !std::isfinite(*run.maximum_forecast_wind_speed_knots))) {
            return invalid_numeric_value("routing metadata");
        }
    }
    return std::string{};
}

}  // namespace

Result<std::string> route_to_json(const RouteResult& route) {
    const Result<std::string> validation = validate_route_numbers(route);
    if (!validation) {
        return validation.error();
    }

    std::string output;
    output.reserve(512 + route.points.size() * 320);
    output.append("{\n  \"schema\":\"route_result_v2\",\n  \"completion\":");
    serialization_detail::append_json_string(
        output,
        to_string(route.completion));
    if (route.completion != RouteCompletion::destination_reached) {
        output.append(",\n  \"partial_reason\":");
        serialization_detail::append_json_string(
            output, to_string(route.completion));
    }
    output.append(",\n  \"departure\":{\"time\":");
    serialization_detail::append_json_string(output, format_utc_time(route.departure_time));
    output.append(",\"source\":");
    serialization_detail::append_json_string(output, to_string(route.departure_source));
    output.append(",\"position\":");
    if (route.points.empty()) {
        output.append("null");
    } else {
        append_coordinate(output, route.points.front().position);
    }

    output.append("},\n  \"arrival\":{\"time\":");
    serialization_detail::append_json_string(output, format_utc_time(route.arrival_time));
    output.append(",\"position\":");
    if (route.points.empty()) {
        output.append("null");
    } else {
        append_coordinate(output, route.points.back().position);
    }

    output.append("},\n  \"forecast\":{\"source\":");
    serialization_detail::append_json_string(output, route.forecast_source);
    output.append("},\n  \"polar\":{\"source\":");
    serialization_detail::append_json_string(output, route.polar_source);
    output.append("},\n  \"diagnostics\":{\"expandedNodes\":");
    output.append(std::to_string(route.diagnostics.expanded_nodes));
    output.append(",\"generatedCandidates\":");
    output.append(std::to_string(route.diagnostics.generated_candidates));
    output.append(",\"retainedCandidates\":");
    output.append(std::to_string(route.diagnostics.retained_candidates));
    output.append(",\"timeSteps\":");
    output.append(std::to_string(route.diagnostics.time_steps));
    output.append(",\"eligibilityEvaluations\":");
    output.append(std::to_string(route.diagnostics.eligibility_evaluations));
    output.append(",\"prunedCandidates\":");
    output.append(std::to_string(route.diagnostics.pruned_candidates));
    output.append(",\"futureProbeMisses\":");
    output.append(std::to_string(route.diagnostics.future_probe_misses));
    if (route.diagnostics.coastal_pruning) {
        const auto& audit = *route.diagnostics.coastal_pruning;
        output.append(",\"coastalPruning\":{\"schemaVersion\":1,\"requested\":");
        serialization_detail::append_json_string(output, audit.requested == CoastalPruningMode::conservative ? "conservative" : "off");
        output.append(",\"effective\":");
        serialization_detail::append_json_string(output, audit.effective == CoastalPruningMode::conservative ? "conservative" : "off");
        output.append(",\"topologyRepresentation\":\"spherical_caps_v1\",\"sourceIdentity\":");
        serialization_detail::append_json_string(output, audit.source_identity);
        output.append(",\"domainIdentity\":");
        serialization_detail::append_json_string(output, audit.domain_identity);
        output.append(",\"topologyDomainSouthwest\":");
        append_coordinate(output, audit.topology_domain_southwest);
        output.append(",\"topologyDomainNortheast\":");
        append_coordinate(output, audit.topology_domain_northeast);
        output.append(",\"topologyDomainGlobalLongitude\":");
        output.append(audit.topology_domain_global_longitude ? "true" : "false");
        output.append(",\"polygonEdgeModel\":");
        serialization_detail::append_json_string(output, audit.polygon_edge_model);
        output.append(",\"strictComparisonToleranceSeconds\":2");
        output.append(",\"topologyLimited\":");
        output.append(audit.topology_limited ? "true" : "false");
        output.append(",\"boundStatus\":");
        serialization_detail::append_json_string(output, audit.bound_status);
        output.append(",\"seedStatus\":");
        serialization_detail::append_json_string(output, audit.seed_status);
        output.append(",\"speedUpperKnots\":");
        if (audit.speed_upper_knots) output.append(std::to_string(*audit.speed_upper_knots));
        else output.append("null");
        output.append(",\"incumbentArrival\":");
        if (audit.incumbent_arrival)
            serialization_detail::append_json_string(output, format_utc_time(*audit.incumbent_arrival));
        else output.append("null");
        const auto count = [&](const char* name, std::size_t value) {
            output.append(",\""); output.append(name); output.append("\":"); output.append(std::to_string(value));
        };
        count("parentExpansionsSkipped", audit.parent_expansions_skipped);
        count("candidatesDisconnected", audit.candidates_disconnected);
        count("candidatesHorizon", audit.candidates_horizon);
        count("candidatesIncumbent", audit.candidates_incumbent);
        count("boundUnavailable", audit.bound_unavailable);
        count("seedTransitionEvaluations", audit.seed_transition_evaluations);
        count("maximumSeedTransitions", audit.maximum_seed_transitions);
        count("topologyWork", audit.topology_work);
        count("topologyCaps", audit.topology_caps);
        output.append(",\"numericalMarginNm\":");
        output.append(std::to_string(audit.topology_numerical_margin_nautical_miles));
        output.append(",\"clearanceNm\":");
        output.append(std::to_string(audit.clearance_nautical_miles));
        output.append(",\"seedActions\":[");
        bool first_action = true;
        for (const auto& action : route.coastal_seed_actions) {
            if (!first_action) output.push_back(',');
            first_action = false;
            output.append("{\"headingDegrees\":"); output.append(std::to_string(action.heading_degrees));
            output.append(",\"durationSeconds\":"); output.append(std::to_string(action.duration.count()));
            output.push_back('}');
        }
        output.append("]}");
    }
    output.push_back('}');
    if (route.run) {
        const auto& run = *route.run;
        output.append(",\n  \"routing\":{\"objective\":\"earliest_arrival\",\"qualityClaim\":\"best_found\",\"solver\":");
        serialization_detail::append_json_string(output, to_string(run.solver));
        output.append(",\"requestedDestination\":");
        append_coordinate(output, run.requested_destination);
        output.append(",\"arrivalRadiusNm\":");
        serialization_detail::append_number(output, run.arrival_radius_nautical_miles);
        output.append(",\"remainingDistanceNm\":");
        serialization_detail::append_number(output, run.remaining_distance_nautical_miles);
        output.append(",\"boatSpeedFactor\":");
        serialization_detail::append_number(output, run.boat_speed_factor);
        output.append(",\"headingStepDegrees\":");
        serialization_detail::append_number(output, run.heading_step_degrees);
        output.append(",\"spatialBucketNm\":");
        serialization_detail::append_number(output, run.spatial_bucket_nautical_miles);
        output.append(",\"maximumIntegrationMinutes\":");
        output.append(std::to_string(run.maximum_integration_step.count()));
        output.append(",\"strategicRetention\":");
        output.append(run.strategic_retention ? "true" : "false");
        output.append(",\"landAvoidance\":");
        output.append(run.land_avoidance ? "true" : "false");
        output.append(",\"windSampling\":");
        serialization_detail::append_json_string(output,
            run.wind_sampling == WindSampling::midpoint ? "midpoint" : "segment_start");
        output.append(",\"abovePolarRange\":");
        serialization_detail::append_json_string(output,
            run.above_polar_range == AbovePolarRangePolicy::no_speed ? "no_speed" : "clamp");
        output.append(",\"maximumForecastWindKnots\":");
        if (run.maximum_forecast_wind_speed_knots) {
            serialization_detail::append_number(output, *run.maximum_forecast_wind_speed_knots);
        } else {
            output.append("null");
        }
        output.append(",\"tackPenaltySeconds\":");
        output.append(std::to_string(run.maneuver.tack_penalty.count()));
        output.append(",\"gybePenaltySeconds\":");
        output.append(std::to_string(run.maneuver.gybe_penalty.count()));
        output.append(",\"forecastInitialization\":");
        serialization_detail::append_json_string(output, format_utc_time(run.forecast_initialization));
        output.append(",\"forecastFirstValid\":");
        serialization_detail::append_json_string(output, format_utc_time(run.forecast_first_valid));
        output.append(",\"forecastLastValid\":");
        serialization_detail::append_json_string(output, format_utc_time(run.forecast_last_valid));
        output.append(",\"warnings\":[");
        for (std::size_t index = 0; index < run.warnings.size(); ++index) {
            if (index != 0U) output.push_back(',');
            serialization_detail::append_json_string(output, run.warnings[index]);
        }
        output.append("]}");
    }
    if (route.lattice_diagnostics.has_value()) {
        const LatticeRouteDiagnostics& lattice = *route.lattice_diagnostics;
        output.append(",\n  \"latticeDiagnostics\":{\"settledLabels\":");
        output.append(std::to_string(lattice.settled_labels));
        output.append(",\"queuedLabels\":");
        output.append(std::to_string(lattice.queued_labels));
        output.append(",\"relaxedLabels\":");
        output.append(std::to_string(lattice.relaxed_labels));
        output.append(",\"waitTransitions\":");
        output.append(std::to_string(lattice.wait_transitions));
        output.append(",\"refinementRuns\":");
        output.append(std::to_string(lattice.refinement_runs));
        output.append(",\"acceptedRefinements\":");
        output.append(std::to_string(lattice.accepted_refinements));
        output.append(",\"subdivisionLevel\":");
        output.append(std::to_string(lattice.subdivision_level));
        output.append(",\"refinementFallback\":");
        output.append(lattice.refinement_fallback ? "true" : "false");
        output.append(",\"reRelaxedLabels\":");
        output.append(std::to_string(lattice.re_relaxed_labels));
        output.append(",\"staleQueueEntries\":");
        output.append(std::to_string(lattice.stale_queue_entries));
        output.append(",\"activeCells\":");
        output.append(std::to_string(lattice.active_cells));
        output.append(",\"activeFaces\":");
        output.append(std::to_string(lattice.active_faces));
        output.append(",\"acceptedCorridorWidthNauticalMiles\":");
        serialization_detail::append_number(
            output, lattice.accepted_corridor_width_nautical_miles);
        output.append(",\"disconnectedRefinements\":");
        output.append(std::to_string(lattice.disconnected_refinements));
        output.append(",\"regressedRefinements\":");
        output.append(std::to_string(lattice.regressed_refinements));
        output.append(",\"fallbackReason\":\"");
        output.append(fallback_reason_name(lattice.fallback_reason));
        output.push_back('"');
        output.push_back('}');
    }
    if (route.environment_diagnostics.has_value()) {
        const EnvironmentDiagnostics& counters = *route.environment_diagnostics;
        output.append(",\n  \"environmentDiagnostics\":{\"currentSamples\":");
        output.append(std::to_string(counters.current_samples));
        output.append(",\"currentRejections\":");
        output.append(std::to_string(counters.current_rejections));
        output.append(",\"waveSamples\":");
        output.append(std::to_string(counters.wave_samples));
        output.append(",\"waveRejections\":");
        output.append(std::to_string(counters.wave_rejections));
        output.append(",\"seaStateEvaluations\":");
        output.append(std::to_string(counters.sea_state_evaluations));
        output.append(",\"landChecks\":");
        output.append(std::to_string(counters.land_checks));
        output.append(",\"landDistanceQueries\":");
        output.append(std::to_string(counters.land_distance_queries));
        output.append(",\"landRejections\":");
        output.append(std::to_string(counters.land_rejections));
        output.append(",\"exclusionChecks\":");
        output.append(std::to_string(counters.exclusion_checks));
        output.append(",\"exclusionGeometryTests\":");
        output.append(std::to_string(counters.exclusion_geometry_tests));
        output.append(",\"exclusionRejections\":");
        output.append(std::to_string(counters.exclusion_rejections));
        output.push_back('}');
    }
    if (route.environment.has_value()) {
        const RouteEnvironmentMetadata& environment = *route.environment;
        output.append(",\n  \"environment\":{\"sampling\":");
        serialization_detail::append_json_string(
            output, to_string(environment.sampling));
        append_provider(output, "currentProvider", environment.current_provider);
        append_provider(output, "waveProvider", environment.wave_provider);
        append_provider(output, "seaStateModel", environment.sea_state_model);
        append_provider(output, "landmask", environment.landmask);
        append_provider(output, "exclusions", environment.exclusions);
        output.append(",\"policies\":{\"current\":");
        serialization_detail::append_json_string(
            output, to_string(environment.current_policy));
        output.append(",\"wave\":");
        serialization_detail::append_json_string(
            output, to_string(environment.wave_policy));
        output.append(",\"land\":");
        serialization_detail::append_json_string(
            output, to_string(environment.land_policy));
        output.push_back('}');
        if (environment.landmask.has_value()) {
            output.append(",\"landResolutionNauticalMiles\":");
            serialization_detail::append_number(
                output, environment.land_resolution_nautical_miles);
            output.append(",\"landInterpolationErrorNauticalMiles\":");
            serialization_detail::append_number(
                output, environment.land_interpolation_error_nautical_miles);
            output.append(",\"landClearanceNauticalMiles\":");
            serialization_detail::append_number(
                output, environment.land_clearance_nautical_miles);
        }
        if (environment.exclusions.has_value()) {
            output.append(",\"exclusionBoundaryPolicy\":");
            serialization_detail::append_json_string(
                output, to_string(environment.exclusion_boundary_policy));
            output.append(",\"exclusionZoneCount\":");
            output.append(std::to_string(environment.exclusion_zone_count));
            output.append(",\"exclusionRevision\":");
            output.append(std::to_string(environment.exclusion_revision));
        }
        output.push_back('}');
    }
    output.append(",\n  \"points\":[");

    bool first = true;
    for (const RoutePoint& point : route.points) {
        if (!first) {
            output.push_back(',');
        }
        first = false;
        output.append("\n    {\"time\":");
        serialization_detail::append_json_string(output, format_utc_time(point.time));
        output.append(",\"position\":");
        append_coordinate(output, point.position);
        output.append(",\"headingDegrees\":");
        serialization_detail::append_number(output, point.heading_degrees);
        output.append(",\"boatSpeedKnots\":");
        serialization_detail::append_number(output, point.boat_speed_knots);
        output.append(",\"trueWindSpeedKnots\":");
        serialization_detail::append_number(output, point.true_wind_speed_knots);
        output.append(",\"trueWindDirectionDegrees\":");
        serialization_detail::append_number(
            output,
            point.true_wind_direction_degrees);
        output.append(",\"cumulativeDistanceNauticalMiles\":");
        serialization_detail::append_number(
            output,
            point.cumulative_distance_nautical_miles);
        if (point.environment.has_value()) {
            const RoutePointEnvironment& environment = *point.environment;
            output.append(",\"environment\":{\"speedOverGroundKnots\":");
            serialization_detail::append_number(
                output, environment.speed_over_ground_knots);
            output.append(",\"courseOverGroundDegrees\":");
            serialization_detail::append_number(
                output, environment.course_over_ground_degrees);
            if (environment.current_applied) {
                output.append(",\"polarWindSpeedKnots\":");
                serialization_detail::append_number(output, environment.polar_wind_speed_knots);
                output.append(",\"polarWindDirectionDegrees\":");
                serialization_detail::append_number(output, environment.polar_wind_direction_degrees);
                output.append(",\"currentEastKnots\":");
                serialization_detail::append_number(
                    output, environment.current_east_knots);
                output.append(",\"currentNorthKnots\":");
                serialization_detail::append_number(
                    output, environment.current_north_knots);
            }
            output.append(",\"flatWaterSpeedKnots\":");
            serialization_detail::append_number(
                output, environment.flat_water_speed_knots);
            if (environment.wave_applied) {
                output.append(",\"significantWaveHeightMetres\":");
                serialization_detail::append_number(
                    output, environment.significant_wave_height_metres);
                output.append(",\"wavePeriodSeconds\":");
                serialization_detail::append_number(
                    output, environment.wave_period_seconds);
                output.append(",\"relativeWaveAngleDegrees\":");
                serialization_detail::append_number(
                    output, environment.relative_wave_angle_degrees);
            }
            output.push_back('}');
        }
        output.push_back('}');
    }
    if (!route.points.empty()) {
        output.push_back('\n');
        output.append("  ");
    }
    output.append("]\n}\n");
    return output;
}

}  // namespace sailroute
