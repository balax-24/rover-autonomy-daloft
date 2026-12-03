## Summary
- What does this change do and why?

## Flight Safety & Fail-Safe Impact
- [ ] Confirmed `allow_auto_takeoff` and `allow_auto_landing` remain `false` in `companion/config.example.json`
- [ ] Verified manual takeover / safety latch behavior is preserved
- [ ] No secrets, tokens, `config.local.json`, flight logs, or model weights are included

## Verification
- [ ] `python3 -m py_compile companion/*.py companion/bridges/*.py`
- [ ] Companion unit tests (`MissionTests`, `GeometryTests`, `HttpTests`, `TakeoverTests`)
- [ ] Documentation / guides updated if behavior changed
