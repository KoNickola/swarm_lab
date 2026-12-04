import { describe, expect, it } from "vitest";
import type { RealConfig } from "./deviceSession";
import { applyVehicleIpModes, automaticVehicleAddress, inferVehicleIpModes } from "./configVehicles";

const fixture = () => ({ vehicles: [
  { vehicle_id: "car3", address: "10.1.1.83" },
  { vehicle_id: "car9", address: "172.16.0.20" },
] }) as RealConfig;

describe("车辆自动与自定义 IP", () => {
  it("按小车编号生成合法主机地址", () => {
    expect(automaticVehicleAddress("car3")).toBe("10.1.1.83");
    expect(automaticVehicleAddress("car9")).toBe("10.1.1.89");
    expect(automaticVehicleAddress("car174")).toBe("10.1.1.254");
  });

  it("不为不支持的编号生成广播地址或错误网段", () => {
    for (const id of ["car0", "car175", "robot3", "car", "car999999999999999999"])
      expect(automaticVehicleAddress(id)).toBeNull();
  });

  it("载入非标准地址时保留自定义模式", () => {
    expect(inferVehicleIpModes(fixture())).toEqual(["auto", "custom"]);
  });

  it("自动地址随编号更新，自定义地址保留且不修改输入对象", () => {
    const base = fixture();
    base.vehicles[0].vehicle_id = "car10";
    base.vehicles[1].vehicle_id = "car11";
    const next = applyVehicleIpModes(base, ["auto", "custom"]);
    expect(next.vehicles.map((v) => v.address)).toEqual(["10.1.1.90", "172.16.0.20"]);
    expect(base.vehicles[0].address).toBe("10.1.1.83");
    expect(applyVehicleIpModes(next, ["auto", "auto"]).vehicles[1].address).toBe("10.1.1.91");
  });
});
