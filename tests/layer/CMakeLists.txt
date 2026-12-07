# g2m_layer_tests: Catch2 v3 over g2m_layers (container, raw encodings, OSM
# clip, release ids/manifests, packs, layer registry, regions, terrain
# derivers, OSM road extraction/rasterisation). Topic tags: [layer],
# [container], [elev], [landcover], [osm], [release], [pack], [region],
# [terrain]; tags become CTest labels.
#
# test_derive_terrain.cpp (PLAN.md G2.1) additionally needs g2m_decode/
# g2m_import (DGM1 fixture import: dgm1::Catalog, import_dem, resolve_region)
# and g2m_server (Server/TileStore, to exercise the elev.base -> terrain.height
# resolver chain) - no other test in this binary does, but pulling all three
# in here is simpler than a second executable just for one test file (same
# call tests/unit/CMakeLists.txt makes for its own test_import_e2e.cpp).
# test_osm_roads.cpp (PLAN.md 6.5) reuses g2m_decode's read_pbf directly, to
# load testdata/fixtures/osm/frankfurt_hoechst.osm.pbf for its own fixture
# test - already linked here for test_derive_terrain.cpp's sake.
# test_osm_paint.cpp (G2.5a-grip G-a) needs alloc_counter.cpp's own global
# operator new/delete override (its "allocation-free" check) - same
# duplicated-per-executable reasoning as tests/phys/CMakeLists.txt's own
# g2m_phys_tests.
add_executable(g2m_layer_tests
  test_container.cpp
  test_raster_encodings.cpp
  test_osm.cpp
  test_osm_roads.cpp
  test_road_geom.cpp
  test_road_geom_xs.cpp
  test_road_geom_enc7.cpp
  test_road_geom_edge.cpp
  test_road_context.cpp
  test_road_rules.cpp
  test_carve_params.cpp
  test_landcover_classifier.cpp
  test_road_cross_section.cpp
  test_road_joins.cpp
  test_road_merge_lane.cpp test_road_gore.cpp
  test_road_lane_graph.cpp
  test_road_surface_plan.cpp
  test_road_lane_profile.cpp
  test_road_marking_table.cpp
  test_road_lane_surface.cpp
  test_road_lane_serving.cpp
  test_road_api.cpp
  test_road_surface.cpp
  test_road_junction.cpp
  test_road_junction_height.cpp
  test_road_completion.cpp
  test_road_furniture.cpp
  test_signal_plan.cpp
  test_road_features.cpp
  test_road_profile.cpp
  test_road_reference.cpp
  test_road_chord_bound.cpp
  test_vertical_profile.cpp
  test_road_dem_sampler.cpp
  test_road_dem_dependencies.cpp
  test_road_attributes.cpp
  test_road_tier.cpp
  test_road_graph.cpp
  test_road_graph_tile.cpp
  test_fields_geom.cpp
  test_soil.cpp
  test_osm_paint.cpp
  test_release.cpp
  test_pack.cpp
  test_region.cpp
  test_derive_terrain.cpp
  test_terrain_pyramid.cpp
  test_terrain_carve.cpp
  test_terrain_class.cpp
  test_road_underpass.cpp
  test_road_overpass.cpp
  test_rail_geom.cpp
  test_places.cpp
  test_roads_overview.cpp
  test_junction_gradient.cpp
  test_portal_continuity.cpp
  test_junction_dump.cpp
  test_junction_fillets.cpp
  alloc_counter.cpp
)
target_link_libraries(g2m_layer_tests PRIVATE
  g2m_layers g2m_decode g2m_import g2m_server
  g2m_test_catch_main g2m_warnings g2m_options
  g2m_fixture_release
  libdeflate::libdeflate_static
)
target_compile_definitions(g2m_layer_tests PRIVATE G2M_SOURCE_DIR="${PROJECT_SOURCE_DIR}")

include(Catch)
catch_discover_tests(g2m_layer_tests ADD_TAGS_AS_LABELS DISCOVERY_MODE PRE_TEST)
