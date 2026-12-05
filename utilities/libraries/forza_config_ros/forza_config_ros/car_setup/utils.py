import yaml
from ruamel.yaml import YAML

# Round-trip YAML: keeps the comments of config/TEMPLATE in the car's files.
_yaml = YAML()
_yaml.width = 120
_yaml.representer.add_representer(
    type(None), lambda representer, _: representer.represent_scalar('tag:yaml.org,2002:null', 'null'))


def ask(prompt: str) -> float:
    return float(input(f'{prompt}: '))


def deep_update(data: dict, values: dict) -> None:
    for key, value in values.items():
        if isinstance(value, dict) and isinstance(data.get(key), dict):
            deep_update(data[key], value)
        else:
            data[key] = value


def update_yaml(path, values: dict) -> None:
    """Overwrite only the given keys (nested) of a YAML file, keep the rest and its comments."""
    data = _yaml.load(path) if path.exists() else None
    if data is None:
        data = {}
    deep_update(data, values)
    _yaml.dump(data, path)
    print(f'  {path.name}:\n' + yaml.safe_dump(values, sort_keys=False))
