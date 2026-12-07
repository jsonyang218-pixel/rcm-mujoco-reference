"""Isolated public guarded module; surface recipe only, no old-label fallback."""
import argparse, json, sys
from pathlib import Path
from evidence import log, OUT
from surface_admission import enforce
from lerobot_training.label_integrity import LabelIntegrityError


def main():
    assert Path(__file__).resolve()==OUT/'implementation/scripts/research/train_terminal_policy_guarded.py'
    parser=argparse.ArgumentParser()
    parser.add_argument('--plan',required=True,type=Path);parser.add_argument('--output-dir',required=True,type=Path)
    mode=parser.add_mutually_exclusive_group(required=True)
    mode.add_argument('--preflight-only',action='store_true');mode.add_argument('--train',action='store_true')
    args=parser.parse_args();args.output_dir.mkdir(parents=True,exist_ok=False)
    try:
        plan=json.loads(args.plan.read_text());bundle,receipt=enforce(plan)
        assert 'torch' not in sys.modules, 'Model dependency imported before admission'
    except LabelIntegrityError as e:
        (args.output_dir/'label_admission.json').write_text(json.dumps(e.report,indent=2))
        log('surface_training_entry_rejected',e.report);return 2
    receipt['preflight_only']=not args.train
    receipt['entrypoint_path']=str(Path(__file__).resolve())
    (args.output_dir/'label_admission.json').write_text(json.dumps(receipt,indent=2))
    log('surface_training_entry_admitted',receipt)
    if args.train:
        from surface_train import train
        train(bundle,plan,args.output_dir)
    return 0


if __name__=='__main__':raise SystemExit(main())
