from pathlib import Path

p = Path(r"D:\EE\project\stm32h750\release\docs\1218解决coreXY（临时）\exp_runner.py")
t = p.read_text(encoding="utf-8")

a = """                                     st["m2_flags"] if st and st.get("ok") else "NA",
                                     st["m2_rpm"] if st and st.get("ok") else "NA", ""])"""
b = """                                     st["m2_flags"] if st and st.get("ok") else "NA",
                                     st["m2_rpm"] if st and st.get("ok") else "NA",
                                     ("retries=%d" % r.get("retries", 0)) if r.get("retries") else ""])"""
assert a in t
t = t.replace(a, b, 1)

a2 = """                            sx, sy, fx, fy, devx, devy, drift, fault, m1f, m1r, m2f, m2r, ""])"""
b2 = """                            sx, sy, fx, fy, devx, devy, drift, fault, m1f, m1r, m2f, m2r,
                            ("retries=%d" % res.get("retries", 0)) if res.get("retries") else ""])"""
assert a2 in t
t = t.replace(a2, b2, 1)

p.write_text(t, encoding="utf-8")
print("patched writers")
