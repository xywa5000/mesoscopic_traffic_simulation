"""
scripts/utils/road_hierarchy.py

Defines the road functional hierarchy and cutoff levels for filtering OSM networks.
Levels are cumulative: specifying a cutoff level includes that level and all higher-order levels.
"""

from typing import Dict, List, Set

# Cumulative ranking of road functional classes (from highest capacity to lowest)
ROAD_HIERARCHY_LEVELS: Dict[str, Dict] = {
    "motorway": {
        "rank": 1,
        "tags": ["motorway", "motorway_link"],
        "name_pl": "Autostrady i obwodnice szybkiego ruchu (AOW / A8 / A4)",
    },
    "trunk": {
        "rank": 2,
        "tags": ["trunk", "trunk_link"],
        "name_pl": "Drogi ekspresowe i główne trasy tranzytowe / krajowe (np. DK94)",
    },
    "primary": {
        "rank": 3,
        "tags": ["primary", "primary_link"],
        "name_pl": "Główne arterie miejskie / drogi wojewódzkie (Legnicka, Powstańców Śl., Grabiszyńska)",
    },
    "secondary": {
        "rank": 4,
        "tags": ["secondary", "secondary_link"],
        "name_pl": "Drogi zbiorcze i powiatowe (Długa, Reymonta, Curie-Skłodowskiej)",
    },
    "tertiary": {
        "rank": 5,
        "tags": ["tertiary", "tertiary_link"],
        "name_pl": "Drogi lokalne kluczowe / gminne tranzytowe",
    },
    "residential": {
        "rank": 6,
        "tags": ["residential", "living_street", "unclassified"],
        "name_pl": "Ulice osiedlowe, dojazdowe i strefy zamieszkania (pełna sieć uliczna)",
    },
    "service": {
        "rank": 7,
        "tags": ["service", "track"],
        "name_pl": "Drogi dojazdowe do posesji, parkingi i drogi wewnętrzne",
    },
}

CUTOFF_CHOICES = list(ROAD_HIERARCHY_LEVELS.keys())


def get_allowed_highway_tags(cutoff: str) -> Set[str]:
    """
    Returns a set of OSM highway tags included up to and including the specified cutoff rank.
    e.g., cutoff='primary' returns motorway + trunk + primary (and their links).
    """
    if cutoff not in ROAD_HIERARCHY_LEVELS:
        raise ValueError(f"Unknown cutoff level '{cutoff}'. Allowed choices: {CUTOFF_CHOICES}")

    target_rank = ROAD_HIERARCHY_LEVELS[cutoff]["rank"]
    allowed = set()
    for level, data in ROAD_HIERARCHY_LEVELS.items():
        if data["rank"] <= target_rank:
            allowed.update(data["tags"])
    return allowed


def get_osmium_filter_expression(cutoff: str) -> str:
    """
    Generates an osmium tags-filter expression for ways matching the cutoff.
    e.g. 'w/highway=motorway,motorway_link,trunk,trunk_link,primary,primary_link'
    """
    allowed_tags = sorted(get_allowed_highway_tags(cutoff))
    return f"w/highway={','.join(allowed_tags)}"


def get_osmium_filter_expressions(cutoff: str) -> List[str]:
    """
    Generates osmium tags-filter expressions including both road ways and traffic signal nodes.
    """
    return [get_osmium_filter_expression(cutoff), "n/highway=traffic_signals"]


def print_hierarchy_guide():
    """Prints a formatted guide to terminal showing available cutoff levels."""
    print("\n--- Dostępne poziomy odcięcia sieci drogowej (Cutoff levels) ---")
    for key, data in ROAD_HIERARCHY_LEVELS.items():
        tags_str = ", ".join(data["tags"])
        print(f"  [{data['rank']}] {key:<12} : {data['name_pl']}")
        print(f"      Tagi OSM   : {tags_str}")
    print("----------------------------------------------------------------\n")
