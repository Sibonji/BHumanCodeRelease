"""Summarize physical restart evidence; never turn a missing fixture into a pass."""
from collections import Counter, defaultdict
from pathlib import Path
import argparse
import json

import run


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('directory',type=Path);a=p.parse_args()
    planned=[run.case_id(c) for c in run.cases()];rows=[]
    for key in planned:
        f=a.directory/key/'result.json'
        if f.is_file():rows.append(json.loads(f.read_text()))
    groups=defaultdict(list)
    for r in rows:groups[(r['play'],r['side'])].append(r)
    counts=Counter(r['status'] for r in rows)
    s=['# Проверка вводов мяча K1 в локальном SimRobot','',f'Завершённые и зарегистрированные случаи: {len(rows)}/{len(planned)}. '+', '.join(f'{k}: {v}' for k,v in sorted(counts.items()))+'.',
       '', 'Оценка по времени симуляции. При своём ударе от ворот нужен контакт стопы исполнителя в режиме игры в мяч, физическое смещение ≥15 см и вынос минимум на 1 м к центру до фактического истечения таймера GC. При чужом вводе отдельный `pass-defence` означает только отсутствие преждевременных касаний нашей команды. Решение `pass-guard` относится только к соблюдению границы площади ворот.', '',
       '| Стандарт | Сторона | Проверено | Полный успех | Только защита/зона | Не прошли | Технические ошибки | Минимальный запас до Ball Free, с |','|---|---|---:|---:|---:|---:|---:|---:|']
    for (kind,side),group in groups.items():
        c=Counter(i['status'] for i in group);m=[r['margin_s'] for r in group if r['status']=='pass' and r['window']=='Ball Free'];s.append(f'| {kind} | {side} | {len(group)} | {c["pass"]} | {c["pass-defence"]+c["pass-guard"]} | {c["fail"]} | {c["error"]} | {min(m) if m else "—"} |')
    s+=['','## Свой удар от ворот: исполнитель и время','', '| Случай | Кто коснулся | Контакт после разрешения, с | Вынос после разрешения, с | Статус |','|---|---:|---:|---:|---|']
    for r in rows:
        if (r['play'],r['side'])!=('goal','own'):continue
        def delta(t):return f"{(r[t]-r['open_ms'])/1000:.2f}" if r.get(t) is not None else '—'
        s.append(f'| {r["case"]} | {r["actor"] or "—"} | {delta("contact_ms")} | {delta("finish_ms") if r["status"]=="pass" else "—"} | {r["status"]} |')
    s+=['','## Не прошли / требуют разбора','']
    for r in rows:
        if r['status'] in ('fail','error'):s.append(f'- `{r["case"]}`: {r["detail"]}. Касались: {r["touched_by"]}. [Трасса]({r["case"]}/sim.log).')
    s+=['','В `summary.csv` — данные всех фактически проведённых прогонов. Результаты относятся к показанным позициям, заявке и конкретной сборке; отсутствие отрицательных примеров не доказывает надёжность при любом расположении игроков.']
    (a.directory/'REPORT.md').write_text('\n'.join(s)+'\n');print('\n'.join(s[:8]));print(a.directory/'REPORT.md')


if __name__=='__main__':main()
