#include "sailroute/coastal_pruning.hpp"
#include "sailroute/router.hpp"
#include "sailroute/serialization.hpp"
#include "routing/geodesy.hpp"
#include "grib_fixture.hpp"
#include "test_support.hpp"

#include <array>
#include <chrono>
#include <iostream>
#include <limits>

using namespace sailroute;
using namespace std::chrono_literals;

namespace {
ExclusionPolygon rectangle(double south, double west, double north, double east) {
    return {{{{south, west}, {south, east}, {north, east}, {north, west}}}, {}};
}
CoastalTopologyOptions topology_options() {
    CoastalTopologyOptions options;
    options.source_identity = "test-polygon-v1";
    options.domain_identity = "world-v1";
    return options;
}
std::shared_ptr<const CoastalTopology> topology(std::vector<ExclusionPolygon> polygons,
    std::vector<Coordinate> probes = {}) {
    auto result = CoastalTopology::from_polygons(std::move(polygons), probes, topology_options());
    REQUIRE(result.has_value());
    return result.value();
}
void enable(RouteRequest& request, std::shared_ptr<const CoastalTopology> geometry) {
    auto& options = request.options.coastal_pruning;
    options.mode = CoastalPruningMode::conservative;
    options.topology = std::move(geometry);
    options.source_identity = options.topology->options().source_identity;
    options.domain_identity = options.topology->options().domain_identity;
}
RouteRequest route_request(const WeatherDataset& weather) {
    RouteRequest request;
    request.start = {1.0, 0.4};
    request.destination = {1.0, 1.3};
    request.departure_time = weather.metadata().first_valid_time;
    request.options.worker_count = 1U;
    request.options.time_step = 30min;
    request.options.use_routing_intervals = false;
    request.options.maximum_route_duration = 12h;
    request.options.heading_step_degrees = 15.0;
    request.options.spatial_bucket_nautical_miles = 2.0;
    request.options.max_nodes_per_bucket = 3U;
    request.options.progress.payload = RoutingProgressPayload::retained_points | RoutingProgressPayload::destination_front;
    request.options.progress.destination_front.mode = DestinationFrontMode::eligible_pre_prune;
    return request;
}
}

TEST_CASE("coastal caps are optimistic against independently constructed legal sphere paths") {
    auto mask = topology({rectangle(-0.2, -0.2, 0.2, 0.2)}, {{0,0}});
    REQUIRE(mask->cap_count() == 1U);
    const Coordinate start{0,-0.5}, end{0,0.5};
    const double direct = detail::great_circle_distance_nautical_miles(start, end);
    const double bound = mask->optimistic_distance_nautical_miles(start, end, 0.0);
    REQUIRE(bound > direct + 1.0);
    // Enumerate many legal detours around the whole square, not just its cap.
    for (double latitude : {-0.3, -0.4, -0.8, 0.3, 0.4, 0.8}) {
        const Coordinate left{latitude,-0.3}, right{latitude,0.3};
        const double feasible = detail::great_circle_distance_nautical_miles(start,left) +
            detail::great_circle_distance_nautical_miles(left,right) +
            detail::great_circle_distance_nautical_miles(right,end);
        REQUIRE(bound <= feasible);
        for (double arrival : {0.1, 1.0, 5.0, 20.0, 100.0}) {
            const double h = mask->optimistic_distance_nautical_miles(start, end, arrival);
            REQUIRE(h >= 0.0);
            REQUIRE(h <= feasible);
            REQUIRE(h <= bound + 1e-6);
        }
    }
    REQUIRE(mask->optimistic_distance_nautical_miles(end,end,0.1) == 0.0);
}

TEST_CASE("coastal caller certified caps preserve immutable proof and need no polygon conversion") {
    auto options = topology_options();
    options.polygon_edges = CoastalPolygonEdges::linear_latitude_longitude;
    std::vector<CoastalTopology::Cap> caps{{{0,0},12.0}};
    auto result = CoastalTopology::from_certified_caps(caps, options);
    REQUIRE(result.has_value());
    REQUIRE(result.value()->caller_certified_caps());
    REQUIRE(!result.value()->native_landmask());
    REQUIRE(result.value()->cap_count() == 1U);
    REQUIRE(result.value()->construction_work() == 1U);
    REQUIRE(!result.value()->options().cancelled);
    const Coordinate a{0,-0.5}, b{0,0.5};
    const double bound = result.value()->optimistic_distance_nautical_miles(a,b,0.0);
    REQUIRE(bound > detail::great_circle_distance_nautical_miles(a,b) + 1.0);
    caps.front().radius_nautical_miles = 0.0;
    REQUIRE_NEAR(result.value()->optimistic_distance_nautical_miles(a,b,0.0),bound,0.0);
    auto polar = CoastalTopology::from_certified_caps({{{89.9,179.9},20.0}}, topology_options());
    REQUIRE(polar.has_value());
    REQUIRE(polar.value()->cap_count() == 1U);
}

TEST_CASE("coastal caller certified cap validation rejects malformed uncovered and oversized inputs") {
    auto options = topology_options();
    for (double radius : {-1.0, 0.0, 6000.0, std::numeric_limits<double>::infinity(),
                          std::numeric_limits<double>::quiet_NaN()}) {
        auto invalid = CoastalTopology::from_certified_caps({{{0,0},radius}}, options);
        REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
    }
    auto invalid = CoastalTopology::from_certified_caps({{{91,0},1.0}}, options);
    REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
    options.domain = {-1,1,179,-179,{},{},false};
    auto wrapped = CoastalTopology::from_certified_caps({{{0,180},5.0}}, options);
    REQUIRE(wrapped.has_value());
    invalid = CoastalTopology::from_certified_caps({{{0,170},5.0}}, options);
    REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
    invalid = CoastalTopology::from_certified_caps({{{0,180},70.0}}, options);
    REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
    options = topology_options();
    options.maximum_caps = 1U;
    auto capped = CoastalTopology::from_certified_caps({{{0,0},1.0},{{1,1},1.0}}, options);
    REQUIRE(!capped && capped.error().code == ErrorCode::resource_limit);
    options.maximum_bytes = sizeof(CoastalTopology) + options.source_identity.size() + options.domain_identity.size() + 2U;
    capped = CoastalTopology::from_certified_caps({{{0,0},1.0}}, options);
    REQUIRE(!capped && capped.error().code == ErrorCode::resource_limit);
    options = topology_options();
    options.cancelled = [] { return true; };
    auto cancelled = CoastalTopology::from_certified_caps({}, options);
    REQUIRE(!cancelled && cancelled.error().code == ErrorCode::cancelled);
}

TEST_CASE("coastal holes narrow channels coverage and antimeridian stay optimistic") {
    auto land = rectangle(-1,-1,1,1);
    land.holes.push_back(rectangle(-0.2,-0.2,0.2,0.2).outer);
    auto holes = topology({land}, {{0,0}, {0.5,0.5}});
    REQUIRE(holes->cap_count() == 1U);
    const Coordinate a{0,-0.1}, b{0,0.1};
    REQUIRE(holes->optimistic_distance_nautical_miles(a,b,0.0) <=
        detail::great_circle_distance_nautical_miles(a,b));
    auto channel = topology({rectangle(-1,-1,-0.01,1), rectangle(0.01,-1,1,1)},
        {{-0.5,0},{0.5,0}});
    REQUIRE(channel->optimistic_distance_nautical_miles({0,-2},{0,2},0.0) <=
        detail::great_circle_distance_nautical_miles({0,-2},{0,2}));
    auto wrapped = topology({rectangle(-0.2,179.8,0.2,-179.8)}, {{0,180}});
    const double ordinary = topology({rectangle(-0.2,-0.2,0.2,0.2)}, {{0,0}})
        ->optimistic_distance_nautical_miles({0,-0.5},{0,0.5},0.1);
    REQUIRE_NEAR(wrapped->optimistic_distance_nautical_miles({0,179.5},{0,-179.5},0.1), ordinary, 1e-7);
    auto options = topology_options();
    options.domain = {-0.1,0.1,-0.1,0.1,{},{},false};
    const std::array<Coordinate,1> probes{{{0.5,0.5}}};
    auto limited = CoastalTopology::from_polygons({land}, probes, options);
    REQUIRE(limited.has_value());
    REQUIRE(limited.value()->cap_count() == 0U);
    REQUIRE(std::isfinite(limited.value()->optimistic_distance_nautical_miles({0,-2},{0,2},0.0)));
}

TEST_CASE("coastal duplicate ring normalization never fills water holes") {
    const auto subdivide = [](ExclusionRing ring) {
        const auto corners = ring.vertices;
        ring.vertices.clear();
        for (std::size_t edge = 0; edge < corners.size(); ++edge) {
            const auto a = corners[edge], b = corners[(edge + 1U) % corners.size()];
            for (int step = 0; step < 20; ++step) {
                const double fraction = static_cast<double>(step) / 20.0;
                ring.vertices.push_back({
                    a.latitude_degrees + fraction * (b.latitude_degrees - a.latitude_degrees),
                    a.longitude_degrees + fraction * (b.longitude_degrees - a.longitude_degrees)});
            }
        }
        return ring;
    };
    ExclusionPolygon plain{
        subdivide(rectangle(-20,-65,20,65).outer),
        {subdivide(rectangle(-10,-55,10,55).outer)}};
    const Coordinate from{-9,50}, to{9,50}, water_probe{0,50}, land_probe{15,50};
    const double legal_distance = detail::great_circle_distance_nautical_miles(from,to);
    const auto reference = topology({plain}, {water_probe});
    REQUIRE(reference->cap_count() == 0U);
    const auto reference_land = topology({plain}, {water_probe,land_probe});
    REQUIRE(reference_land->cap_count() == 1U);

    for (int variant = 0; variant < 3; ++variant) {
        auto repeated = plain;
        auto& hole = repeated.holes.front().vertices;
        const auto southwest = hole.front();
        // Exact review reproducer: 400 copies of the hole's SW vertex skewed
        // the raw centroid opposite the validated, duplicate-free centroid.
        hole.insert(hole.begin(), 400U, southwest);
        if (variant > 0) {
            hole.insert(hole.end(), 40U, southwest);
            auto& outer = repeated.outer.vertices;
            const auto first = outer.front();
            outer.insert(outer.begin(), 400U, first);
            outer.insert(outer.end(), 40U, first);
        }
        if (variant == 2) {
            // Also exercise the validator's angular duplicate tolerance.
            hole.insert(hole.begin() + 1, {southwest.latitude_degrees + 1.0e-9,
                southwest.longitude_degrees + 1.0e-9});
        }
        auto enforcement = ExclusionZoneSet::create(
            {{"duplicate-hole","synthetic",1,{},{},{repeated}}}, {"test","synthetic","1"});
        REQUIRE(enforcement.has_value());
        REQUIRE(!enforcement.value().contains(water_probe, TimePoint{}, ExclusionBoundaryPolicy::boundary_excluded));
        REQUIRE(!enforcement.value().intersects_segment(from, TimePoint{}, to, TimePoint{} + 1h,
            ExclusionBoundaryPolicy::boundary_excluded).violated);
        auto options = topology_options();
        options.maximum_work = 10'000'000U;
        const std::array<Coordinate,1> water_probes{{water_probe}};
        const auto duplicated = CoastalTopology::from_polygons({repeated}, water_probes, options);
        REQUIRE(duplicated.has_value());
        const double bound = duplicated.value()->optimistic_distance_nautical_miles(from,to,0.0);
        std::cout << "DUPLICATE_HOLE_REGRESSION variant=" << variant
                  << " bound_nm=" << bound << " legal_nm=" << legal_distance << '\n';
        REQUIRE(bound <= legal_distance);
        REQUIRE(duplicated.value()->cap_count() == 0U);
        REQUIRE_NEAR(bound, reference->optimistic_distance_nautical_miles(from,to,0.0), 1.0e-8);
        const std::array<Coordinate,2> mixed_probes{{water_probe,land_probe}};
        const auto duplicated_land = CoastalTopology::from_polygons({repeated}, mixed_probes, options);
        REQUIRE(duplicated_land.has_value());
        REQUIRE(duplicated_land.value()->cap_count() == reference_land->cap_count());
        REQUIRE_NEAR(duplicated_land.value()->optimistic_distance_nautical_miles(from,to,0.0),
            reference_land->optimistic_distance_nautical_miles(from,to,0.0), 1.0e-8);
    }
}

TEST_CASE("coastal linear longitude latitude polygons use certified erosion not spherical substitution") {
    auto polygon = rectangle(-0.2,-0.2,0.2,0.2);
    const auto corners = polygon.outer.vertices;
    polygon.outer.vertices.clear();
    for (std::size_t edge=0; edge<4U; ++edge) {
        const auto a = corners[edge], b = corners[(edge+1U)%4U];
        for (int step=0; step<8; ++step) {
            const double f = static_cast<double>(step)/8.0;
            polygon.outer.vertices.push_back({a.latitude_degrees + f*(b.latitude_degrees-a.latitude_degrees),
                a.longitude_degrees + f*(b.longitude_degrees-a.longitude_degrees)});
        }
    }
    auto options = topology_options();
    options.polygon_edges = CoastalPolygonEdges::linear_latitude_longitude;
    const std::array<Coordinate,1> probes{{{0,0}}};
    auto linear = CoastalTopology::from_polygons({polygon}, probes, options);
    REQUIRE(linear.has_value());
    REQUIRE(linear.value()->cap_count() == 1U);
    const auto spherical = topology({polygon}, {{0,0}});
    const Coordinate a{0,-0.5}, b{0,0.5};
    const double direct = detail::great_circle_distance_nautical_miles(a,b);
    const double h = linear.value()->optimistic_distance_nautical_miles(a,b,0.0,1.0);
    REQUIRE(h > direct);
    REQUIRE(h <= spherical->optimistic_distance_nautical_miles(a,b,0.0));
    REQUIRE(linear.value()->optimistic_distance_nautical_miles(a,b,0.0,100.0) <= direct);
}

TEST_CASE("coastal topology cancellation budgets source and solver mismatch fail explicitly") {
    auto options = topology_options();
    options.cancelled = [] { return true; };
    auto cancelled = CoastalTopology::from_polygons({rectangle(-1,-1,1,1)}, {}, options);
    REQUIRE(!cancelled);
    REQUIRE(cancelled.error().code == ErrorCode::cancelled);
    options.cancelled = {};
    options.maximum_work = 1U;
    auto limited = CoastalTopology::from_polygons({rectangle(-1,-1,1,1)}, {}, options);
    REQUIRE(!limited);
    REQUIRE(limited.error().code == ErrorCode::resource_limit);
    const test::ConstantWindGribFixture fixture;
    const auto weather = WeatherDataset::load(fixture.path());
    REQUIRE(weather.has_value());
    Router router{weather.value()};
    auto request = route_request(weather.value());
    request.options.segment_eligibility = [](const auto&) { return true; };
    enable(request, topology({rectangle(-2,-2,-1,-1)}));
    request.options.coastal_pruning.domain_identity = "different-domain";
    auto invalid = router.optimize(request);
    REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
    request.options.coastal_pruning.domain_identity = "world-v1";
    request.options.coastal_pruning.clearance_nautical_miles = 1.0;
    invalid = router.optimize(request);
    REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
    request.options.coastal_pruning.clearance_nautical_miles = 0.0;
    request.options.solver = RoutingSolver::time_dependent_lattice;
    invalid = router.optimize(request);
    REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
}

TEST_CASE("coastal validated seed cuts main and northern expansions with retained front audit") {
    const test::ConstantWindGribFixture fixture;
    const auto weather = WeatherDataset::load(fixture.path());
    REQUIRE(weather.has_value());
    Router router{weather.value()};
    auto request = route_request(weather.value());
    const auto land = rectangle(1.08,0.72,1.8,1.1);
    auto zones = ExclusionZoneSet::create({{"coast","test",1,{},{},{land}}}, {"test","test","1"});
    REQUIRE(zones.has_value());
    std::size_t northern = 0U;
    request.options.segment_eligibility = [&](const RouteSegmentView& segment) {
        if (segment.parent.position.latitude_degrees > 1.15) ++northern;
        return !zones.value().intersects_segment(segment.parent.position,segment.parent.time,
            segment.candidate.position,segment.candidate.time,ExclusionBoundaryPolicy::boundary_excluded).violated;
    };
    const auto begin = std::chrono::steady_clock::now();
    std::size_t off_northern_parents = 0U, on_northern_parents = 0U;
    auto baseline = router.optimize_view(request, [&](const RoutingProgressView& view) {
        for (const auto position : view.retained_points)
            if (position.latitude_degrees > 1.15) ++off_northern_parents;
    });
    REQUIRE(baseline.has_value());
    REQUIRE(baseline.value().completion == RouteCompletion::destination_reached);
    const std::size_t off_northern = northern;
    const auto middle = std::chrono::steady_clock::now();
    northern = 0U;
    // The six-mile cap is strictly inside the enforced peninsula, independent
    // of polygon edge representation. This exercises the default-source ABI
    // handoff in which the application supplies its own certified land subset.
    auto cap_options = topology_options();
    cap_options.polygon_edges = CoastalPolygonEdges::linear_latitude_longitude;
    auto caps = CoastalTopology::from_certified_caps({{{1.45,0.9},6.0}}, cap_options);
    REQUIRE(caps.has_value());
    enable(request, caps.value());
    CoastalPruningDiagnostics previous;
    bool retained_progress = false;
    auto pruned = router.optimize_view(request, [&](const RoutingProgressView& view) {
        REQUIRE(view.diagnostics.coastal_pruning.has_value());
        const auto& audit = *view.diagnostics.coastal_pruning;
        REQUIRE(audit.candidates_incumbent >= previous.candidates_incumbent);
        REQUIRE(audit.seed_transition_evaluations >= previous.seed_transition_evaluations);
        previous = audit;
        if (!view.retained_points.empty()) {
            REQUIRE(view.post_proof_retained_front);
            retained_progress = true;
            for (const auto position : view.retained_points)
                if (position.latitude_degrees > 1.15) ++on_northern_parents;
            for (const auto& segment : view.destination_front.segments)
                REQUIRE(segment.point_offset + segment.point_count <= view.destination_front.points.size());
        }
    });
    REQUIRE(pruned.has_value());
    REQUIRE(pruned.value().completion == RouteCompletion::destination_reached);
    REQUIRE(pruned.value().arrival_time <= baseline.value().arrival_time + 2s);
    const auto& audit = *pruned.value().diagnostics.coastal_pruning;
    REQUIRE(audit.seed_status == "validated");
    REQUIRE(audit.polygon_edge_model == "caller_certified_caps");
    REQUIRE(audit.incumbent_arrival.has_value());
    REQUIRE(audit.candidates_incumbent + audit.candidates_horizon > 0U);
    REQUIRE(pruned.value().diagnostics.expanded_nodes < baseline.value().diagnostics.expanded_nodes);
    REQUIRE(retained_progress);
    std::cout << "COASTAL_BENCHMARK off_expanded=" << baseline.value().diagnostics.expanded_nodes
        << " on_expanded=" << pruned.value().diagnostics.expanded_nodes
        << " off_northern_segments=" << off_northern << " on_northern_segments=" << northern
        << " off_northern_parents=" << off_northern_parents << " on_northern_parents=" << on_northern_parents
        << " seed_transitions=" << audit.seed_transition_evaluations
        << " prep_work=" << audit.topology_work
        << " off_ms=" << std::chrono::duration_cast<std::chrono::milliseconds>(middle-begin).count()
        << " on_ms=" << std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now()-middle).count() << '\n';
    REQUIRE(northern * 2U <= off_northern);
    REQUIRE(on_northern_parents * 2U <= off_northern_parents);
    const auto json = route_to_json(pruned.value());
    REQUIRE(json.has_value());
    REQUIRE(json.value().find("\"coastalPruning\"") != std::string::npos);
    REQUIRE(json.value().find("\"seedStatus\":\"validated\"") != std::string::npos);
    auto replay_request = request;
    replay_request.options.coastal_pruning.mode = CoastalPruningMode::off;
    const auto replay = router.evaluate_actions(replay_request, pruned.value().coastal_seed_actions);
    REQUIRE(replay.has_value());
    REQUIRE(replay.value().arrival_time >= pruned.value().arrival_time);
    for (const auto& point : replay.value().points) {
        auto bound = router.coastal_remaining_bound(request, point.position);
        REQUIRE(bound.has_value());
        REQUIRE(bound.value().status == CoastalBoundStatus::available);
        REQUIRE(bound.value().optimistic_seconds <=
            std::chrono::duration<double>(replay.value().arrival_time - point.time).count() + 2.0);
    }
    request.options.worker_count = 2U;
    const auto parallel = router.optimize(request);
    REQUIRE(parallel.has_value());
    REQUIRE(parallel.value().arrival_time == pruned.value().arrival_time);
    REQUIRE(parallel.value().diagnostics.expanded_nodes == pruned.value().diagnostics.expanded_nodes);
    REQUIRE(parallel.value().diagnostics.coastal_pruning->candidates_incumbent == audit.candidates_incumbent);
}

TEST_CASE("coastal unknown current disables time pruning and preserves exact off result") {
    const test::ConstantWindGribFixture fixture;
    const auto weather = WeatherDataset::load(fixture.path());
    REQUIRE(weather.has_value());
    RoutingEnvironment environment;
    const auto current = make_uniform_current_provider({15,0}, {"fast","test","1"});
    REQUIRE(current.has_value());
    environment.currents.provider = current.value();
    Router router{weather.value(), VesselPolar::default_racer_cruiser_45ft(), environment};
    auto request = route_request(weather.value());
    request.options.segment_eligibility = [](const auto&) { return true; };
    auto baseline = router.optimize(request);
    REQUIRE(baseline.has_value());
    enable(request, topology({rectangle(-2,-2,-1,-1)}));
    request.options.coastal_pruning.maximum_seed_transitions = 0U;
    auto pruned = router.optimize(request);
    REQUIRE(pruned.has_value());
    const auto& audit = *pruned.value().diagnostics.coastal_pruning;
    REQUIRE(!audit.speed_upper_knots);
    REQUIRE(audit.bound_unavailable > 0U);
    REQUIRE(audit.candidates_horizon == 0U && audit.candidates_incumbent == 0U);
    REQUIRE(pruned.value().arrival_time == baseline.value().arrival_time);
    REQUIRE(pruned.value().diagnostics.expanded_nodes == baseline.value().diagnostics.expanded_nodes);
}

TEST_CASE("coastal invalid seed is never an incumbent and cancellation remains an error") {
    const test::ConstantWindGribFixture fixture;
    const auto weather = WeatherDataset::load(fixture.path());
    REQUIRE(weather.has_value());
    Router router{weather.value()};
    auto request = route_request(weather.value());
    request.options.segment_eligibility = [](const auto&) { return true; };
    enable(request, topology({rectangle(-2,-2,-1,-1)}));
    request.options.coastal_pruning.maximum_seed_transitions = 1U;
    auto result = router.optimize(request);
    REQUIRE(result.has_value());
    REQUIRE(result.value().diagnostics.coastal_pruning->seed_status == "budget_exhausted");
    REQUIRE(result.value().diagnostics.coastal_pruning->seed_transition_evaluations == 1U);
    auto cancelled = router.optimize_view(request, [](const RoutingProgressView&) {
        return RoutingProgressDecision::cancel;
    });
    REQUIRE(!cancelled && cancelled.error().code == ErrorCode::cancelled);
    request.options.coastal_pruning.cancelled = [] { return true; };
    cancelled = router.optimize(request);
    REQUIRE(!cancelled && cancelled.error().code == ErrorCode::cancelled);
}

TEST_CASE("coastal signed distance subtracts uncertainty and keeps exact source identity") {
    auto mask = SignedDistanceLandmask::create({-1,-1,1,1,3,3,false}, std::vector<double>(9,-0.1),
        {{"sdf","test","1"},60,0.2});
    REQUIRE(mask.has_value());
    const std::array<Coordinate,2> probes{{{0,0},{10,10}}};
    auto result = CoastalTopology::from_landmask(mask.value(), probes, topology_options());
    REQUIRE(result.has_value());
    REQUIRE(result.value()->cap_count() == 0U);
    REQUIRE(result.value()->matches_landmask(mask.value()));
    auto different = SignedDistanceLandmask::create({-1,-1,1,1,3,3,false}, std::vector<double>(9,-0.1),
        {{"sdf","test","1"},60,0.2});
    REQUIRE(different.has_value());
    REQUIRE(!result.value()->matches_landmask(different.value()));
}

TEST_CASE("coastal horizon proof preserves legal partial and opening exclusions are relaxed") {
    const test::ConstantWindGribFixture fixture;
    const auto weather = WeatherDataset::load(fixture.path());
    REQUIRE(weather.has_value());
    auto request = route_request(weather.value());
    request.options.segment_eligibility = [](const auto&) { return true; };
    enable(request, topology({}));
    request.options.maximum_route_duration = 1h;
    request.options.coastal_pruning.maximum_seed_transitions = 0U;
    Router router{weather.value()};
    auto partial = router.optimize(request);
    REQUIRE(partial.has_value());
    REQUIRE(partial.value().completion == RouteCompletion::duration_exhausted);
    REQUIRE(partial.value().points.front().position.longitude_degrees == request.start.longitude_degrees);
    REQUIRE(!partial.value().diagnostics.coastal_pruning->incumbent_arrival);
    REQUIRE(partial.value().diagnostics.coastal_pruning->parent_expansions_skipped == 1U);
    request.options.maximum_route_duration = 48h;
    request.destination = {1.0,2.0};
    partial = router.optimize(request);
    REQUIRE(partial.has_value());
    REQUIRE(partial.value().completion == RouteCompletion::destination_reached ||
        partial.value().completion == RouteCompletion::forecast_exhausted);
    request = route_request(weather.value());
    request.options.segment_eligibility = [](const auto&) { return true; };
    enable(request, topology({}));
    RoutingEnvironment environment;
    auto opening = ExclusionZoneSet::create({{"opening","test",1,{},*request.departure_time + 10min,
        {rectangle(0.8,0.55,1.2,0.65)}}}, {"test","test","1"});
    REQUIRE(opening.has_value());
    environment.exclusions.zones = opening.value();
    Router timed{weather.value(), VesselPolar::default_racer_cruiser_45ft(), environment};
    const auto result = timed.optimize(request);
    REQUIRE(result.has_value());
    REQUIRE(result.value().completion == RouteCompletion::destination_reached);
    REQUIRE(result.value().diagnostics.coastal_pruning->seed_status == "validated");
}

TEST_CASE("coastal unusable control proposal cannot suppress feasible search") {
    const test::ConstantWindGribFixture fixture;
    const auto weather = WeatherDataset::load(fixture.path());
    REQUIRE(weather.has_value());
    auto request = route_request(weather.value());
    request.options.segment_eligibility = [](const auto&) { return true; };
    enable(request, topology({}));
    request.options.coastal_pruning.seed_actions = {{0.0, 1h}};
    Router router{weather.value()};
    const auto result = router.optimize(request);
    REQUIRE(result.has_value());
    REQUIRE(result.value().diagnostics.coastal_pruning->seed_status == "no_feasible_seed");
    REQUIRE(result.value().completion == RouteCompletion::destination_reached);
    request.options.coastal_pruning.seed_actions = {{90.0, 0s}};
    const auto invalid = router.optimize(request);
    REQUIRE(!invalid && invalid.error().code == ErrorCode::invalid_argument);
}

TEST_CASE("coastal seed preserves invalid environmental model errors") {
    class AcceleratingModel final : public SeaStatePerformanceModel {
        ProviderMetadata metadata_{"invalid","synthetic","1"};
    public:
        const ProviderMetadata& metadata() const noexcept override { return metadata_; }
        double derated_speed_knots(const SeaStateInput& input) const override {
            return input.flat_water_speed_knots + 100.0;
        }
    };
    const test::ConstantWindGribFixture fixture;
    const auto weather = WeatherDataset::load(fixture.path());
    REQUIRE(weather.has_value());
    RoutingEnvironment environment;
    const auto waves = make_uniform_wave_provider({1,5,0}, {"waves","synthetic","1"});
    REQUIRE(waves.has_value());
    environment.waves.provider = waves.value();
    environment.waves.model = std::make_shared<AcceleratingModel>();
    auto request = route_request(weather.value());
    request.options.segment_eligibility = [](const auto&) { return true; };
    Router router{weather.value(), VesselPolar::default_racer_cruiser_45ft(), environment};
    auto off = router.optimize(request);
    REQUIRE(!off);
    enable(request, topology({}));
    auto on = router.optimize(request);
    REQUIRE(!on);
    REQUIRE(on.error().code == off.error().code);
}
