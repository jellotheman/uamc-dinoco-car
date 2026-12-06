"""ROS domain reservation for practice and replay launches."""


REPLAY_DOMAIN = '97'


def live_domain(environment, default):
    value = environment.get('ROS_DOMAIN_ID', default)
    if not value.isascii() or not value.isdecimal() or str(int(value)) != value:
        raise ValueError('ROS_DOMAIN_ID must be a canonical decimal integer')
    domain = int(value)
    if domain > 232:
        raise ValueError('ROS_DOMAIN_ID must be between 0 and 232')
    if value == REPLAY_DOMAIN:
        raise RuntimeError(f'ROS domain {REPLAY_DOMAIN} is reserved for isolated rehearsal replay')
    return value
