import { useLayoutEffect, useRef, type ComponentPropsWithoutRef } from "react";

type Props = Omit<ComponentPropsWithoutRef<"input">, "type" | "value" | "defaultValue" | "onChange" | "onBlur"> & {
  value: number | null | undefined;
  nullable?: boolean;
  onValueChange: (value: number | null) => void;
};

export default function NumericInput({ value, nullable, onValueChange, ...props }: Props) {
  const input = useRef<HTMLInputElement>(null);
  const display = typeof value === "number" && Number.isFinite(value) ? String(value) : "";
  const initial = useRef(display);

  useLayoutEffect(() => {
    const field = input.current;
    if (!field) return;
    // Keep the browser's editing buffer when the model echoes the value just entered.
    if (document.activeElement === field && field.valueAsNumber === value) return;
    if (field.value !== display || field.validity.badInput) field.value = display;
  }, [value, display]);

  return <input {...props} ref={input} type="number" defaultValue={initial.current}
    onChange={(event) => {
      const field = event.currentTarget;
      if (field.validity.badInput) return;
      if (Number.isFinite(field.valueAsNumber)) onValueChange(field.valueAsNumber);
      else if (nullable && field.value === "") onValueChange(null);
    }}
    onBlur={(event) => {
      const field = event.currentTarget;
      if (field.validity.badInput || (!nullable && field.value === "")) field.value = display;
    }} />;
}
