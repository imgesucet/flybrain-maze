"""Build the mushroom-body pack from FlyWire v783 (run once, after `uv run flybrain-data download`).

  uv run python -m fly_tricks.build_pack [--side right] [--min-syn 3]

Takes the uniglomerular antennal-lobe projection neurons (ALPN, cell_sub_class
"uniglomerular") and the Kenyon cells of one hemisphere, sums PN->KC synapses per glomerulus
(the glomerulus is the PN cell type's prefix, e.g. DA1_lPN -> DA1), and saves
(n_kc x n_glomeruli) counts to src/fly_tricks/mb_pack.npz (a few hundred KB).
Also stores the APL<->KC counts as metadata (the model approximates APL feedback as top-k).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[4]
DATA = ROOT / "data"
OUT = Path(__file__).parent / "mb_pack.npz"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--side", default="right")
    ap.add_argument("--min-syn", type=int, default=3)
    a = ap.parse_args(argv)
    ann = pd.read_csv(DATA / "Supplemental_file1_neuron_annotations.tsv", sep="\t", low_memory=False)
    side = ann.side == a.side
    kc = ann[side & (ann.cell_class == "Kenyon_Cell")]
    pn = ann[side & (ann.cell_class == "ALPN")]
    print("PN sub classes:", pn.cell_sub_class.value_counts().to_dict())
    pn = pn[pn.cell_sub_class.astype(str).str.contains("uniglomerular", na=False)]
    pn = pn.assign(glom=pn.cell_type.astype(str).str.split("_").str[0])
    apl = ann[side & (ann.cell_type == "APL")]
    print(f"{len(pn)} uniglomerular PNs in {pn.glom.nunique()} glomeruli, {len(kc)} KCs, APL {len(apl)}")

    con = pd.read_feather(DATA / "proofread_connections_783.feather")
    pre_c = "pre_pt_root_id" if "pre_pt_root_id" in con else "pre_root_id"
    post_c = "post_pt_root_id" if "post_pt_root_id" in con else "post_root_id"
    syn_c = "syn_count" if "syn_count" in con else [c for c in con.columns if "syn" in c][0]
    e = con[con[pre_c].isin(pn.root_id) & con[post_c].isin(kc.root_id)]
    e = e.groupby([pre_c, post_c], as_index=False)[syn_c].sum()
    e = e[e[syn_c] >= a.min_syn]
    glom_of = dict(zip(pn.root_id, pn.glom, strict=True))
    e = e.assign(glom=e[pre_c].map(glom_of))
    m = e.groupby([post_c, "glom"])[syn_c].sum().unstack(fill_value=0)
    kc_ids = m.index.to_numpy()
    kc_type = dict(zip(kc.root_id, kc.cell_type, strict=True))

    apl_kc = kc_apl = 0
    if len(apl):
        ar = apl.root_id.iloc[0]
        apl_kc = int(con[(con[pre_c] == ar) & con[post_c].isin(kc.root_id)][syn_c].sum())
        kc_apl = int(con[con[pre_c].isin(kc.root_id) & (con[post_c] == ar)][syn_c].sum())

    claws = (m.to_numpy() > 0).sum(1)
    meta = {
        "source": "FlyWire FAFB v783 (Dorkenwald et al. 2024; Schlegel et al. 2024), CC BY 4.0",
        "side": a.side,
        "min_syn": a.min_syn,
        "n_pn": int(len(pn)),
        "n_kc_connected": int(len(kc_ids)),
        "n_glomeruli": int(m.shape[1]),
        "pn_kc_synapses": int(m.to_numpy().sum()),
        "glomeruli_per_kc_mean": float(claws.mean()),
        "apl_to_kc_synapses": apl_kc,
        "kc_to_apl_synapses": kc_apl,
    }
    np.savez_compressed(
        OUT,
        pn_kc=m.to_numpy().astype(np.int32),
        glomeruli=np.array(m.columns.astype(str)),
        kc_types=np.array([str(kc_type.get(i, "")) for i in kc_ids]),
        kc_ids=kc_ids.astype(np.int64),
        meta=np.array(meta, dtype=object),
    )
    print(meta)
    print("wrote", OUT, f"{OUT.stat().st_size / 1024:.0f} KB")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
