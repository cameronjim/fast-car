import { useEffect, useState } from "preact/hooks";
import { parseNum } from "./prefs";
import { Icon } from "./ui";

/** A slider and a number box for one value. Empty box (or reset) means the profile's own value. */
export function NumRow(p: {
  label: string;
  unit: string;
  value: number | null;
  min: number;
  max: number;
  /** The number box may go above the slider's range (rarely needed values). */
  inputMax?: number;
  step: number;
  /** Where the slider rests while the value is the profile's own. */
  fallback: number;
  error?: string;
  nullable?: boolean;
  /** The profile may set its own value, so the resting slider position is not the real value. */
  fallbackUnknown?: boolean;
  /** What a null value means, when it is not "the profile" (for example "speed cap (0.5)"). */
  defaultLabel?: string;
  /** The value differs from the default: marked. */
  changed?: boolean;
  onChange: (v: number | null) => void;
}) {
  const nullable = p.nullable ?? true;
  const show = (v: number | null) => (v === null ? "" : String(Number(v.toFixed(3))));
  const [text, setText] = useState(show(p.value));
  useEffect(() => {
    const parsed = parseNum(text);
    if (parsed !== p.value && !(Number.isNaN(parsed) && p.value === null)) setText(show(p.value));
  }, [p.value]);
  const bad = !!p.error || Number.isNaN(parseNum(text));
  const isDefault = p.value === null;
  return (
    <div class={`numrow ${bad ? "bad" : ""}`}>
      <div class="numrow-head">
        <span class={p.changed ? "changed" : ""} title={p.changed ? "Changed from the default" : undefined}>{p.label}</span>
        <span class={`numrow-val num ${isDefault ? "muted" : ""}`}>{isDefault ? (p.defaultLabel ?? (p.fallbackUnknown ? "profile" : `profile (${p.fallback})`)) : `${show(p.value)} ${p.unit}`}</span>
      </div>
      <div class="numrow-ctl">
        <input
          type="range"
          class={isDefault ? "dim" : ""}
          min={p.min}
          max={p.max}
          step={p.step}
          value={Math.min(p.max, Math.max(p.min, p.value ?? p.fallback))}
          aria-label={`${p.label} slider`}
          onInput={(e) => {
            const v = Number(e.currentTarget.value);
            setText(show(v));
            p.onChange(v);
          }}
        />
        <input
          type="number"
          inputMode="decimal"
          class="numbox"
          min={p.min}
          max={p.inputMax ?? p.max}
          step={p.step}
          value={text}
          placeholder={nullable ? "profile" : String(p.fallback)}
          aria-label={`${p.label} in ${p.unit}`}
          aria-invalid={bad}
          onInput={(e) => {
            const t = e.currentTarget.value;
            setText(t);
            const v = parseNum(t);
            if (v === null) p.onChange(nullable ? null : p.fallback);
            else if (!Number.isNaN(v)) p.onChange(v);
          }}
        />
        <button
          class="iconbtn"
          title={nullable ? "Back to the profile's value" : "Back to the default"}
          aria-label={`Reset ${p.label}`}
          disabled={nullable ? isDefault : p.value === p.fallback}
          onClick={() => {
            setText(nullable ? "" : show(p.fallback));
            p.onChange(nullable ? null : p.fallback);
          }}
        >
          <Icon name="reset" size={15} />
        </button>
      </div>
      {bad && <span class="field-err">{p.error ?? "not a number"}</span>}
    </div>
  );
}
