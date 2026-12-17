import { createElement, type ReactNode } from "react";
import type { RealConfig } from "./deviceSession";

// React creates MathML nodes inside the math element using the native namespace.
const mathNode = (tag: string, ...children: ReactNode[]) => createElement(tag, null, ...children);
const variable = (value: string) => mathNode("mi", value);
const operator = (value: string) => mathNode("mo", value);
const number = (value: string) => mathNode("mn", value);
const row = (...parts: ReactNode[]) => mathNode("mrow", ...parts);
const sub = (value: string, index: string) => mathNode("msub", variable(value), variable(index));
const subSup = (value: string, index: string, power: ReactNode) =>
  mathNode("msubsup", variable(value), variable(index), power);
const fraction = (top: ReactNode, bottom: ReactNode) => mathNode("mfrac", top, bottom);
const sum = (index: ReactNode) => mathNode("munder", operator("∑"), index);
const parens = (...parts: ReactNode[]) => row(operator("("), ...parts, operator(")"));
const equals = (left: ReactNode, ...right: ReactNode[]) => row(left, operator("="), ...right);

type Equation = { label: string; expression: ReactNode; primary?: boolean };
type Note = { symbol: ReactNode; description: ReactNode };

function Formula({ title, equations, notes, children }: {
  title: string;
  equations: Equation[];
  notes: Note[];
  children: ReactNode;
}) {
  return (
    <section className="control-formula" aria-label={title}>
      <h4>{title}</h4>
      <dl className="control-formula-equations">
        {equations.map(({ label, expression, primary }) => (
          <div className={primary ? "control-formula-primary" : undefined} key={label}>
            <dt>{label}</dt>
            <dd>{createElement("math", { display: "block" }, expression)}</dd>
          </div>
        ))}
      </dl>
      <dl className="control-formula-notes">
        {notes.map(({ symbol, description }, index) => (
          <div key={index}>
            <dt>{symbol}</dt>
            <dd>{description}</dd>
          </div>
        ))}
      </dl>
      <p className="control-formula-detail">{children}</p>
    </section>
  );
}

export function FormationFormula({ config }: { config: RealConfig }) {
  const edgeError = sub("ε", "ij");
  const output = sub("u", "i");
  const neighbors = sub("𝒩", "i");

  if (config.algorithm === "subspace") {
    const time = parens(variable("t"));
    const activeNeighbors = row(variable("j"), operator("∈"), neighbors, time);
    return (
      <Formula title="Subspace · 矩阵权公式" equations={[
        { label: "边约束残差", expression: equals(edgeError,
          sub("A", "ij"), time, parens(sub("p", "j"), operator("−"), sub("p", "i"), operator("−"), sub("b", "ij"))) },
        { label: "编队速度", primary: true, expression: equals(output,
          variable("k"), sum(activeNeighbors), edgeError, operator("+"), sub("Z", "i"), variable("w"), time) },
      ]} notes={[
        { symbol: <>A<sub>ij</sub>(t) / b<sub>ij</sub></>, description: "当前阶段的边矩阵 / 边偏置" },
        { symbol: <>𝒩<sub>i</sub>(t)</>, description: "启用边上状态有效的邻车" },
        { symbol: <>k / Z<sub>i</sub>w(t)</>, description: "反馈增益 / 任务模态合成速度" },
      ]}>
        平台仿真和真实实验对编队反馈与任务速度的合成结果按模长限速。
      </Formula>
    );
  }

  if (config.algorithm !== "bearing" && config.algorithm !== "bearing_projection") return null;

  const based = config.formation_control.bearing_mode === "bearing_based";
  const vector = based ? "r" : "g";
  const error = { label: based ? "相对位移误差" : "单位方向误差", expression: equals(edgeError,
    sub(vector, "ij"), operator("−"), subSup(vector, "ij", operator("∗"))) };
  const neighborSum = sum(row(variable("j"), operator("∈"), neighbors));
  const degree = sub("d", "i");
  const bearingNotes: Note[] = [
    { symbol: <>r<sub>ij</sub> / r<sub>ij</sub><sup>∗</sup></>, description: "实测相对位移 pⱼ − pᵢ / 期望相对位移" },
    { symbol: <>g<sub>ij</sub> / g<sub>ij</sub><sup>∗</sup></>, description: "实测 / 期望相对位移的单位方向" },
    { symbol: <>𝒩<sub>i</sub> / d<sub>i</sub></>, description: "有效出边指向的邻车 / 有效出边数" },
  ];
  const limits = "修正量受逐轴限幅及可选角度死区约束。";

  if (config.algorithm === "bearing_projection") {
    const projection = sub("P", "ij");
    return (
      <Formula title="Bearing · 投影矩阵公式" equations={[
        error,
        { label: "正交投影矩阵", expression: equals(projection,
          variable("I"), operator("−"), sub("g", "ij"), subSup("g", "ij", variable("T"))) },
        { label: "编队修正量", primary: true, expression: equals(output,
          fraction(sub("k", "p"), degree), neighborSum, projection, edgeError) },
      ]} notes={[
        ...bearingNotes,
        { symbol: <>k<sub>p</sub></>, description: "投影反馈增益" },
      ]}>
        {limits}
      </Formula>
    );
  }

  const meanError = sub("e", "i");
  return (
    <Formula title="Bearing · 向量 PI 公式" equations={[
      error,
      { label: "邻边平均误差", expression: equals(meanError,
        fraction(number("1"), degree), neighborSum, edgeError) },
      { label: "编队修正量", primary: true, expression: equals(output,
        sub("k", "p"), meanError, operator("+"), sub("k", "i"), sub("I", "i")) },
    ]} notes={[
      ...bearingNotes,
      { symbol: <>I<sub>i</sub></>, description: "滑动时间窗内的误差积分，逐轴限幅" },
    ]}>
      {limits}
    </Formula>
  );
}

const chassisInputs: Record<string, string> = {
  differential: "速度环比较平面速度模长，航向环使用归一到 [−π, π] 的目标与实测航向差。",
  projected: "纵向速度环将目标车体系纵向速度下限设为零，再与实测纵向速度比较。",
  mecanum: "车体系纵向、横向速度各使用独立的 PID 状态。",
};

export function PidFormula({ controller }: { controller?: string }) {
  const error = sub("e", "n");
  const integral = sub("I", "n");
  const derivative = sub("D", "n");
  const windowIntegral = sub("S", "n");
  const limit = mathNode("msub", variable("I"), mathNode("mtext", "max"));
  return (
    <Formula title={controller ? "底盘离散 PID 公式" : "位置闭环离散 PID 公式"} equations={[
      { label: "跟踪误差", expression: equals(error, sub("r", "n"), operator("−"), sub("y", "n")) },
      { label: "滑动窗口积分", expression: equals(windowIntegral, sum(variable("j")), sub("e", "j"),
        subSup("Δt", "j", mathNode("mtext", "窗内"))) },
      { label: "积分限幅", expression: equals(integral, variable("clip"),
        parens(windowIntegral, operator(","), operator("−"), limit, operator(","), limit)) },
      { label: "误差差分", expression: equals(derivative,
        fraction(row(error, operator("−"), mathNode("msub", variable("e"), row(variable("n"), operator("−"), number("1")))), sub("Δt", "n"))) },
      { label: "PID 输出", primary: true, expression: equals(sub("u", "n"),
        sub("K", "p"), error, operator("+"), sub("K", "i"), integral, operator("+"), sub("K", "d"), derivative) },
    ]} notes={[
      { symbol: <>r<sub>n</sub> / y<sub>n</sub></>, description: "第 n 次采样的目标值 / 实测值" },
      { symbol: <>Δt<sub>n</sub> / Δt<sub>j</sub><sup>窗内</sup></>, description: "实际采样间隔 / 第 j 段落在滑动窗口内的时长" },
      { symbol: <>I<sub>max</sub> / D<sub>n</sub></>, description: "积分限幅 / 误差变化率，首次更新时为零" },
    ]}>
      {controller
        ? <>设置输出限幅时，PID 输出再截取到相应范围。{chassisInputs[controller]}</>
        : <>点选移动和复位的 X、Y 位置误差分别进入 PID，平台仿真和真实实验对合成速度限幅。</>}
    </Formula>
  );
}
