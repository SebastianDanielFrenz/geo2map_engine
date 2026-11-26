# g2m_batch_bench

Manual batch-size measurement (Windows only, not in CTest/CI). Results and the chosen `tile_batch_max_keys`: docs/pipeline/acquisition.md
"Batch size measurement". Rerun (release build; no other CI or build running while it times):

    g2m_batch_bench build-store --pbf-index <osm index dir> --golden <tiles list> --store <S:\...\store> --scope bench --tiles 6000
    g2m_batch_bench list-keys   --golden <tiles list> --store <store> --scope bench
    g2m_batch_bench run --server <g2m_server.exe> --store <store> --scope bench --limits data/acquisition/limits.json --out <dir>

Outputs and stores go under S:\claude_code\_scratch\<session>\, never C:.
