# Bought parts

One YAML per part; the file name is the `id`. CAD (`forge/partslib.py`), the shopping list (`forge/bom.py`) and the power check (`forge/power.py`) read these. Change a size here and the pocket moves. Do not rename keys.

| Key | Meaning |
| --- | --- |
| `dims_mm` | sizes in mm |
| `fit_critical` | sizes that decide whether a print fits; each needs a numeric source |
| `sources` | per size: `url`, `kind`, `value`, `seen` (day read) |
| `assumed` | sizes with no source; never cut a tight fit from one |
| `trust` | `two_sources_agree`: every critical size has two origins within 0.3 mm. `one_source`: at least one has only one. `conflict`: a source is more than 0.3 mm off. Anything but the first needs a gauge print or an adjustable mount |
| `mass_g`, `mass_basis` | `read`, `calculated` or `estimate`. Weigh estimates when parts arrive |
| `electrical` | A and V at `v_nom`. For a converter `i_max_a` is the continuous output; for a battery it is our derated limit |
| `price_usd`, `pack` | one piece, and the pack you must buy |
| `kit` | records with the same `kit` come in ONE box: pay for it once |
| `included_with` | comes with that part, price 0 |
| `no_buy_reason` | no shop link, and why |
| `link_checked.how` | `fetched`: the page was opened that day. `search_snippet`: only a search result was read, so open it before buying |
| `open_try` | what happened when we tried to open such a page |

"Two origins" means two web hosts (or two GitHub repositories). It cannot see a shop copying the maker's number, so it is a floor, not a proof.

Checks: `uv run python checks/c3_parts.py` (offline) and `uv run python checks/c3_links.py` (online).
