"""ROS parameters of a tracker entry in config/trackers.yaml.

An entry (see that file) has the pluginlib `class` and, for the Nav2 host, the parameters of its
two nodes. The host reads one ROS parameters file with a section per node, named after the
tracker instance: the host node `/tracker/<name>` and its costmap `/tracker/<name>_costmap`.
"""

import yaml

NAMESPACE = '/tracker'


class _UniqueKeyLoader(yaml.SafeLoader):
    """A safe loader that rejects a repeated mapping key instead of keeping the last one."""

    def construct_mapping(self, node, deep=False):
        seen = set()
        for key_node, _ in node.value:
            key = self.construct_object(key_node, deep=True)
            if key in seen:
                raise yaml.constructor.ConstructorError(
                    None, None, f'duplicate key {key!r}', key_node.start_mark)
            seen.add(key)
        return super().construct_mapping(node, deep)


def parse_trackers(stream):
    """The entries of config/trackers.yaml from an open stream; a repeated key is an error."""
    return yaml.load(stream, Loader=_UniqueKeyLoader)  # noqa: S506 (a SafeLoader subclass)


def load_trackers(path):
    """The entries of config/trackers.yaml (the launch passes the file from the share directory)."""
    with open(path, encoding='utf-8') as stream:
        return parse_trackers(stream)


def parameters_file_content(entry, name, *, use_sim_time=False):
    """The ROS parameters-file content (a dict) for tracker instance `name` of an entry.

    The controller plugin's parameters sit under its `controller_name` on the host node, which is
    how a ROS parameters file spells `<controller_name>.<parameter>`.
    """
    host = dict(entry['host'])
    host[host['controller_name']] = dict(entry['controller'])
    host['use_sim_time'] = use_sim_time
    costmap = dict(entry['costmap'])
    costmap['use_sim_time'] = use_sim_time
    return {
        f'{NAMESPACE}/{name}': {'ros__parameters': host},
        f'{NAMESPACE}/{name}_costmap': {'ros__parameters': costmap},
    }


def write_parameters_file(entry, name, path, *, use_sim_time=False):
    with open(path, 'w', encoding='utf-8') as stream:
        yaml.safe_dump(parameters_file_content(entry, name, use_sim_time=use_sim_time), stream)
