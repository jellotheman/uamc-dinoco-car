from uamc_sim import signal_scenarios, truth_config


def test_signal_cases_select_lamps_and_observer_faults_without_mutating_base():
    manifest = {'signals': {'tl_junction': {'phases': [{'state': 'red', 'duration_s': 10}],
                                             'repeat': True}}}
    green = signal_scenarios.manifest_for_case(manifest, 'green')
    assert green['signals']['tl_junction']['phases'][0]['state'] == 'green'
    assert manifest['signals']['tl_junction']['phases'][0]['state'] == 'red'
    changing = signal_scenarios.manifest_for_case(manifest, 'red_green')
    assert [phase['state'] for phase in changing['signals']['tl_junction']['phases']] == ['red', 'green']
    blocked = signal_scenarios.observer_for_case(truth_config.parameters(), 'blocked')
    assert blocked['occupied_zones'] == ['z_junction_north_exit']
    stale = signal_scenarios.observer_for_case(truth_config.parameters(), 'stale')
    assert stale['signal_observation_mode'] == 'stale'
    unknown = signal_scenarios.observer_for_case(truth_config.parameters(), 'unknown')
    assert unknown['signal_observation_mode'] == 'unknown'
