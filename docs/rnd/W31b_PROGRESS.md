# W31b progress (base: the chassis plate's w0 arm behind PIP_DECK_PLATE, ≥ 70 g of base trims, the pod-foot → belly joint)

Base commit: 955a8d2 (this worktree's branch)

Brief: W30a's plated deck passes every case except the 15 mm threshold bump under w0 (posts model 14.7 MPa vs 12, 0.82×):
the w0 quarter is not on the plate. Build both options behind a switch: `PIP_DECK_PLATE=full` (the plate + a w0 arm, the
lead's default, only if ≥ 70 g of honest $0 base trims keep the base ≤ 10 kg) and `PIP_DECK_PLATE=w30a` (today's plate);
size the pod foot → belly joint (W30a open item); re-run the joined-deck FEA (both models, every case), tool access,
integration / spacing / assembly_check / swept, harness_cad, tip + threshold (scratch params override), guide checker.

## Done
- (starting)

## Next
- PIP_DECK_PLATE switch + the w0 arm in base.CHASSIS; FEA iterations (bump w0, posts model).

## Resume
```
cd /home/user/VSCodeQuickstart/.claude/worktrees/agent-a0bee065c89d26f6e
git log --oneline 955a8d2..HEAD
```
