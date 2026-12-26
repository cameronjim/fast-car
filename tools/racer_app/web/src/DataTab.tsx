// The Runs tab: every recorded run grouped by day, the command that copies one to this computer,
// delete (two steps, never the run being recorded), then how full the disk is.

import { useState } from "preact/hooks";
import type { BagInfo } from "./api";
import { useApp, useNow } from "./ctx";
import { copyCommand, diskBar, fmtGb, fmtRunDate, groupByDay } from "./data";
import { fmtBagSize, fmtGrowth } from "./model";
import { ActionButton, Card, Icon, Skeleton } from "./ui";
import { ageLabel } from "./view";

export function DataTab() {
  const c = useApp();
  const info = c.bagsInfo;
  return (
    <div class="stack-col">
      {!c.agentUp && info && <OfflineNote />}
      <Card title="Runs" icon="list" label="Runs" badge={<span class="muted">{info ? info.bags.length : ""}</span>}>
        {info === null && (
          <div aria-busy="true" aria-label="Loading runs" class="stack-col">
            {Array.from({ length: 3 }, (_, i) => <Skeleton key={i} h={44} />)}
            {!c.agentUp && <div class="sub">Car offline. The list loads when it answers.</div>}
          </div>
        )}
        {info && info.bags.length === 0 && <div class="empty">No runs yet. Every drive is recorded and appears here.</div>}
        {groupByDay(info?.bags ?? []).map((g) => (
          <section key={g.day} aria-label={g.day}>
            <h3 class="section">{g.day}</h3>
            <ul class="runs">
              {g.runs.map((b) => (
                <RunRow key={b.name} bag={b} />
              ))}
            </ul>
          </section>
        ))}
      </Card>
      <Disk />
    </div>
  );
}

function OfflineNote() {
  const c = useApp();
  const now = useNow(1000);
  return (
    <div class="warnline" role="status">
      Car offline. This list is from the last contact{c.agentLastSeen ? `, ${ageLabel((now - c.agentLastSeen) / 1000)}` : ""}.
    </div>
  );
}

function RunRow({ bag: b }: { bag: BagInfo }) {
  const c = useApp();
  const [copied, setCopied] = useState<"no" | "yes" | "by-hand">("no");
  const cmd = copyCommand(c.bagsInfo?.user, c.carHost, c.bagsInfo?.bag_dir, b.name);
  const when = fmtRunDate(b.mtime);

  const copy = async () => {
    try {
      await navigator.clipboard.writeText(cmd!);
      setCopied("yes");
      setTimeout(() => setCopied("no"), 4000);
    } catch {
      // No clipboard (plain http on a phone): show the command so it can be copied by hand.
      setCopied("by-hand");
    }
  };

  return (
    <li class={`run ${b.active ? "active" : ""}`}>
      <div class="run-main">
        <div class="run-date num">
          {when}
          {b.active && <span class="pill lvl-red rec">REC</span>}
        </div>
        <div class="run-name">{b.name}</div>
      </div>
      <div class="run-size num">
        {fmtBagSize(b.size_mb)}
        {b.active && <small>{fmtGrowth(b.growth_mb_s)}</small>}
      </div>
      <div class="run-act">
        <button class="btn sm" disabled={!cmd} aria-label={`Copy command for ${b.name}`} onClick={() => void copy()}>
          <Icon name={copied === "yes" ? "check" : "copy"} />
          {copied === "yes" ? "Copied" : "Copy command"}
        </button>
        <ActionButton
          label="Delete"
          icon="trash"
          ariaLabel={`Delete ${b.name}`}
          pendingLabel="Deleting..."
          successLabel="Deleted"
          confirm="Delete for good?"
          variant="ghost"
          size="sm"
          disabled={b.active || !c.agentUp}
          onAction={() => c.act(() => c.api.deleteBag(b.name), `Delete ${b.name}`)}
        />
      </div>
      <div class="run-note run-warn" role="status">
        This cannot be undone, and the app cannot tell whether you copied this run.
      </div>
      {b.active && <div class="run-note sub">Being recorded, so it cannot be deleted. Stop the car first.</div>}
      {!cmd && <div class="run-note sub">No copy command: the folder name or path is not safe to paste.</div>}
      {copied === "yes" && <div class="run-note sub" role="status">Paste it in Terminal on your computer.</div>}
      {copied === "by-hand" && cmd && (
        <label class="run-note field">
          <span>This browser cannot copy. Select the command and copy it by hand.</span>
          <input type="text" readOnly value={cmd} onFocus={(e) => e.currentTarget.select()} />
        </label>
      )}
    </li>
  );
}

function Disk() {
  const c = useApp();
  const info = c.bagsInfo;
  const bar = diskBar(info, c.status?.thresholds.disk_red_gb ?? 5);
  return (
    <Card title="Disk" icon="disk" label="Disk">
      {info === null ? (
        <Skeleton h={28} />
      ) : (
        <>
          <div class="diskline num">
            <span class={bar.level === "green" ? "" : `lvl-${bar.level}`}>
              <b>{fmtGb(bar.freeGb)}</b> free of {fmtGb(bar.totalGb)}
              {bar.level === "red" ? ". Too full to record" : bar.level === "amber" ? ". Getting full" : ""}
            </span>
            <span class="muted">Runs use {fmtGb(bar.bagsGb)}</span>
          </div>
          <div class="diskbar slim" role="img" aria-label={`Disk: ${fmtGb(bar.bagsGb)} of runs, ${fmtGb(bar.freeGb)} free`}>
            <span class="seg-bags" style={{ width: `${bar.bagsPct}%` }} />
            <span class="seg-other" style={{ width: `${bar.otherPct}%` }} />
          </div>
        </>
      )}
      <details class="fold">
        <summary>Free up space</summary>
        <p class="sub">
          Removes leftover Docker images and build cache on the car. It keeps your runs, the running containers and the images they use. The next software build may take longer.
        </p>
        <ActionButton
          label="Clean up"
          icon="trash"
          pendingLabel="Cleaning..."
          successLabel="Cleaned"
          confirm="Clean up now?"
          disabled={!c.agentUp}
          onAction={async () => {
            try {
              const r = await c.act(() => c.api.cleanup(), "Clean up");
              c.setLastOutput({ title: "Clean up", text: String(r.output ?? r.message ?? "") });
              return r;
            } catch (e) {
              const out = (e as { body?: { output?: string } }).body?.output;
              if (out) c.setLastOutput({ title: "Clean up (failed)", text: out });
              throw e;
            }
          }}
        />
      </details>
    </Card>
  );
}
