"""
Promote a checkpoint (from checkpoints/, or any other .zip) into
swing_policy.zip + best_model/ in one step, instead of typing out several
cp commands by hand -- that manual sequence is exactly the kind of thing
that's easy to fumble (wrong path, forgetting a file, forgetting to back
up first), and this collapses it into one command with the risky parts
handled automatically.

WHAT IT DOES, IN ORDER:
  1. Backs up whatever's currently in swing_policy.zip, vec_normalize.pkl,
     and best_model/ into a fresh timestamped folder -- nothing is ever
     just overwritten without a copy kept.
  2. Copies the chosen checkpoint into BOTH swing_policy.zip (what
     train.py resumes from) and best_model/best_model.zip (what
     evaluate.py checks by default) -- both need updating for a promotion
     to actually take effect; copying only one was a mistake made earlier
     in this project.
  3. Copies the current vec_normalize.pkl into
     best_model/best_vec_normalize.pkl to keep them paired (see the
     caveat below).
  4. Archives evaluate_log.csv (if present) to a timestamped file and
     starts a fresh one. WHY: auto_train.py's decline/stall/streak checks
     read consecutive best_model/best_model rows as if they're one
     continuous trend. A promotion deliberately swaps in different
     weights -- comparing a post-promotion round against pre-promotion
     history isn't a fair "is training declining" signal, it's comparing
     across a deliberate reset. Starting a fresh log means the next
     several rounds are judged only against each other, not against
     whatever happened before this promotion.

CAVEAT, same as scan_checkpoints.py: checkpoints from checkpoints/ don't
have their own matched VecNormalize snapshot unless they were saved after
the train.py save_vecnormalize fix -- this uses whichever vec_normalize.pkl
currently exists, an approximation for anything but the very latest
checkpoint.

Run locally:
    python promote_checkpoint.py checkpoints/swing_ppo_4863232_steps.zip
"""
import os
import re
import shutil
import subprocess
import sys
from datetime import datetime, timezone

SWING_POLICY = "swing_policy.zip"
VECNORM_PATH = "vec_normalize.pkl"
BEST_MODEL_DIR = "best_model"
BEST_MODEL_ZIP = os.path.join(BEST_MODEL_DIR, "best_model.zip")
BEST_VECNORM = os.path.join(BEST_MODEL_DIR, "best_vec_normalize.pkl")
LOG_PATH = "evaluate_log.csv"


def main():
    if len(sys.argv) != 2:
        print("Usage: python promote_checkpoint.py <path-to-checkpoint.zip>")
        print("Example: python promote_checkpoint.py checkpoints/swing_ppo_4863232_steps.zip")
        sys.exit(1)

    checkpoint_path = sys.argv[1]
    if not os.path.exists(checkpoint_path):
        print(f"!! {checkpoint_path} doesn't exist -- nothing to promote.")
        sys.exit(1)
    # 2026-12-27 cleanup: pair the checkpoint with ITS OWN VecNormalize snapshot (train.py saves one
    # beside every checkpoint: swing_ppo_vecnormalize_<step>_steps.pkl), not whatever vec_normalize.pkl
    # happens to hold now; fall back to that only for very old checkpoints that have none.
    m = re.search(r"swing_ppo_(\d+)_steps\.zip$", checkpoint_path)
    own_vn = os.path.join(os.path.dirname(checkpoint_path), f"swing_ppo_vecnormalize_{m.group(1)}_steps.pkl") if m else ""
    vn_src = own_vn if own_vn and os.path.exists(own_vn) else VECNORM_PATH
    if not os.path.exists(vn_src):
        print(f"!! no VecNormalize file to pair with the checkpoint ({own_vn or VECNORM_PATH}).")
        sys.exit(1)
    if vn_src == VECNORM_PATH:
        print(f"(no per-checkpoint VecNormalize file found -- pairing with the current {VECNORM_PATH})")

    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S")

    # 1. Back up current state.
    backup_dir = f"pre_promotion_backup_{stamp}"
    os.makedirs(backup_dir, exist_ok=True)
    for src in [SWING_POLICY, VECNORM_PATH, BEST_MODEL_ZIP, BEST_VECNORM, os.path.join("pi", "policy.npz")]:
        if os.path.exists(src):
            shutil.copy2(src, os.path.join(backup_dir, os.path.basename(src)))
    print(f"Backed up current state to {backup_dir}/")

    # 2 & 3. Promote.
    os.makedirs(BEST_MODEL_DIR, exist_ok=True)
    shutil.copy2(checkpoint_path, SWING_POLICY)
    shutil.copy2(checkpoint_path, BEST_MODEL_ZIP)
    shutil.copy2(vn_src, BEST_VECNORM)
    if vn_src != VECNORM_PATH:
        shutil.copy2(vn_src, VECNORM_PATH)
    print(f"Promoted {checkpoint_path} -> {SWING_POLICY} and {BEST_MODEL_ZIP}")
    print(f"Paired it with {vn_src} -> {BEST_VECNORM}" + (f" and {VECNORM_PATH}" if vn_src != VECNORM_PATH else ""))
    score = os.path.join(BEST_MODEL_DIR, "chain_score.json")
    if os.path.exists(score):
        os.remove(score)          # it described the old best model
    r = subprocess.run([sys.executable, os.path.join("pi", "export_policy.py")])
    print("Re-exported pi/policy.npz from the new best_model/." if r.returncode == 0 else
          "!! pi/export_policy.py FAILED -- pi/policy.npz is still the OLD policy; export it by hand.")

    # 4. Fresh evaluate_log.csv so trend detection doesn't span the
    # promotion boundary.
    if os.path.exists(LOG_PATH):
        archive_path = f"evaluate_log_before_promotion_{stamp}.csv"
        os.rename(LOG_PATH, archive_path)
        print(f"Archived old {LOG_PATH} -> {archive_path} (nothing lost, still "
              f"readable) and starting a fresh log, so auto_train.py's decline/"
              f"stall/streak checks judge the next rounds against each other, "
              f"not against pre-promotion history.")
    else:
        print(f"No existing {LOG_PATH} to archive -- starting fresh anyway.")

    print(f"\nDone. Ready to resume with: python auto_train.py")
    print("Note: promote_by_chain.py (run by auto_train.py) chooses best_model/ by the full chain "
          "automatically; this script is for promoting one checkpoint by hand.")


if __name__ == "__main__":
    main()
