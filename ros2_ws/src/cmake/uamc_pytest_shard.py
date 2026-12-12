"""pytest plugin that runs one slice of a test file's cases (the pytest counterpart of
GoogleTest's GTEST_TOTAL_SHARDS / GTEST_SHARD_INDEX).

Enabled by uamc_add_sharded_pytest (uamc_sharded_gtest.cmake), which puts this directory on
PYTHONPATH and passes `-p uamc_pytest_shard`. With UAMC_PYTEST_SHARDS=n and
UAMC_PYTEST_SHARD_INDEX=k, test number i (in collection order) runs only when i % n == k, so the
n slices together run every case exactly once, and a case added later needs no list update.
Without the variables the plugin does nothing.
"""
import os


def pytest_collection_modifyitems(config, items):
    total = int(os.environ.get('UAMC_PYTEST_SHARDS', '0') or 0)
    if total <= 1:
        return
    index = int(os.environ['UAMC_PYTEST_SHARD_INDEX'])
    keep, drop = [], []
    for position, item in enumerate(items):
        (keep if position % total == index else drop).append(item)
    config.hook.pytest_deselected(items=drop)
    items[:] = keep
