"use strict";

const $ = id => document.getElementById(id);
function el(tag, props = {}, ...children) {
  const element = document.createElement(tag);
  for (const [key, value] of Object.entries(props)) {
    if (key === "className") element.className = value;
    else if (key === "onClick") element.addEventListener("click", value);
    else if (value != null && value !== false) element.setAttribute(key, value === true ? "" : value);
  }
  element.append(...children.flat().filter(item => item != null));
  return element;
}

const sections = [
  ["home", "总览", "设备检查与当前进度", ""],
  ["task0", "读取现场配置", "查零位、重力模型、增益和 effort", "0"],
  ["task1", "量板、称重和照片", "记录实物尺寸、重量和安装证据", "1"],
  ["task2", "断电复测", "断电前后拍同一块板，各 10 帧", "2"],
  ["task3", "改前跟踪试验", "保存目标，录指令、反馈和打点时间", "3"],
  ["task5", "拍夹爪几何", "左手 8 帧、右手 6 帧", "5"],
  ["task4", "重力补偿与复测", "记录师兄给的参数，用原目标录改后基线", "4"],
  ["task6", "板角验收", "两个板位，每个板位验收 4 个角点", "6"],
  ["export", "打包回传", "把当前会话的结果生成一个 ZIP", ""],
];
const cameras = [
  ["chest", "胸前相机"], ["left_wrist", "左腕相机"], ["right_wrist", "右腕相机"],
];
const task1Photos = [
  ["board", "连续 10 格的带尺照片"],
  ["left-front", "左夹爪正面"], ["left-side", "左夹爪侧面"], ["left-top", "左夹爪俯视"],
  ["right-front", "右夹爪正面"], ["right-side", "右夹爪侧面"], ["right-top", "右夹爪俯视"],
  ["left-open", "左夹爪全开带尺照片"], ["left-closed", "左夹爪全闭带尺照片"],
  ["left-wrist", "左腕遮挡图（可直接拍）"], ["right-wrist", "右腕遮挡图（可直接拍）"],
];
const pointIds = [1, 2].flatMap(board => [1, 2, 3, 4].map(index => "B" + board + "P" + index));
const drafts = Object.create(null);
let state = {forms: {}, files: {}, counts: {}, status: {}, check: {}, online: {}, job: {}};
let current = "home";
let connected = false;
let promptKey = "";
let timerBegan = 0;
let toastTimer;
let previewBusy = false;

function say(message, error = false) {
  const toast = $("toast");
  toast.textContent = message;
  toast.className = "toast" + (error ? " error" : "");
  toast.hidden = false;
  clearTimeout(toastTimer);
  toastTimer = setTimeout(() => { toast.hidden = true; }, error ? 7000 : 3000);
}

async function post(path, body = {}, file = null) {
  const headers = {"X-Workbench-Token": state.token || ""};
  if (file) headers["X-Filename"] = encodeURIComponent(file.name);
  else headers["Content-Type"] = "application/json";
  const response = await fetch(path, {method: "POST", headers, body: file || JSON.stringify(body)});
  const result = await response.json();
  if (!response.ok) throw new Error(result.error || "操作失败");
  return result;
}

async function refresh() {
  try {
    const response = await fetch("/api/state", {cache: "no-store"});
    if (!response.ok) throw new Error("工作台连接失败");
    state = await response.json();
    connected = true;
  } catch {
    connected = false;
  }
  paintState();
}

async function action(callback, message, button) {
  if (button) button.disabled = true;
  try {
    await callback();
    if (message) say(message);
  } catch (error) {
    say(error.message, true);
  } finally {
    await refresh();
    if (button && !button.dataset.job) button.disabled = false;
  }
}

function button(label, callback, options = {}) {
  const node = el("button", {type: "button", className: options.secondary ? "ghost" : ""}, label);
  node.addEventListener("click", () => action(callback, options.message, node));
  return node;
}

function start(name, label, secondary = false) {
  const node = button(label, async () => {
    await post("/api/start", {name});
    $("operation").hidden = false;
    $("operation").scrollIntoView({block: "nearest", behavior: "smooth"});
  }, {secondary});
  node.dataset.job = name;
  return node;
}

function badge(text = "待采集", good = false) {
  return el("span", {className: "pill " + (good ? "good" : "pending")}, text);
}

function done(key) {
  return (state.status[key] || "").startsWith("已") || state.status[key] === "数据已齐";
}

function nav() {
  const root = $("navigation");
  root.replaceChildren();
  for (const [index, [key, title, , number]] of sections.entries()) {
    if (index === 1 || index === 6) {
      root.append(el("p", {className: "nav-heading"}, index === 1 ? "第一趟现场" : "回传后复测"));
    }
    root.append(el("a", {className: "nav-item" + (current === key ? " active" : ""),
      href: "#" + key, "aria-current": current === key ? "page" : null},
      el("span", {className: "nav-code"}, number === "" ? (key === "home" ? "↳" : "ZIP") : "T" + number),
      title, number === "" ? null : el("span", {className: "nav-dot", "data-nav-status": key})));
  }
}

function panel(title, ...content) {
  return el("section", {className: "panel"}, el("div", {className: "panel-head"}, el("h2", {}, title)), ...content);
}

function lead(...content) { return el("p", {}, ...content); }
function steps(...items) { return el("ol", {className: "steps"}, items.map(item => el("li", {}, item))); }
function actions(...children) { return el("div", {className: "buttons"}, ...children); }
function value(name, fallback = "—") { return el("span", {"data-live": name}, fallback); }

function heading(key) {
  const [, title, description, number] = sections.find(row => row[0] === key);
  return el("header", {className: "page-title"},
    number === "" ? null : el("p", {className: "eyebrow"}, "任务 " + number),
    el("h1", {}, title), el("p", {className: "subtitle"}, description));
}

function home() {
  return [
    el("section", {className: "panel hero"},
      el("div", {},
        el("p", {className: "eyebrow"}, "CALIB 02"),
        el("h1", {}, "装回夹爪后的补测"),
        el("p", {className: "subtitle"}, "相机外参已求出。先检查 Jetson 上的三路相机和两臂反馈，再按任务填写资料、采样并回传。"),
        actions(start("check", "检查相机和双臂"), el("a", {href: "#task1", className: "button ghost"}, "开始量板与称重"))),
      el("div", {className: "check-block"},
        el("h3", {}, "设备检查"), el("div", {id: "home-check"}, badge("尚未实测")),
        el("p", {className: "local-path", "data-live": "session"}, "正在读取会话路径"))),
    el("div", {className: "stat-grid"},
      [["zero", "断电前后照片"], ["tool", "夹爪几何照片"], ["targets", "跟踪目标"], ["points", "板角验收点"]]
        .map(([key, label]) => el("div", {className: "stat"}, el("b", {"data-live": key}, "—"), el("span", {}, label)))),
    panel("工作流程", el("div", {className: "flow-rows"},
      sections.filter(row => row[3] !== "").map(([key, title, description, number]) =>
        el("a", {className: "flow-row", href: "#" + key},
          el("span", {className: "row-code"}, "任务 " + number),
          el("div", {}, el("strong", {}, title), el("p", {}, description)),
          el("span", {"data-status": key}))))),
  ];
}

function data(group) {
  return drafts[group] || (drafts[group] = JSON.parse(JSON.stringify(state.forms[group] || {})));
}

function field(group, key, label, options = {}) {
  const values = data(group);
  const input = options.area
    ? el("textarea", {"aria-label": label, placeholder: options.placeholder}, values[key] || "")
    : el("input", {type: options.numeric ? "number" : "text", "aria-label": label,
      step: options.numeric ? "any" : null, min: options.numeric ? "0" : null,
      placeholder: options.placeholder});
  input.value = values[key] || "";
  input.addEventListener("input", () => { values[key] = input.value; });
  return el("label", {className: "field" + (options.full ? " full" : "")}, label, input);
}

function checkBox(group, key, label) {
  const values = data(group);
  const input = el("input", {type:"checkbox"});
  input.checked = !!values[key];
  input.addEventListener("change", () => { values[key] = input.checked; });
  return el("label", {className: "checkbox"}, input, label);
}

function save(group, label = "保存表单") {
  return button(label, () => post("/api/form/" + group, data(group)), {message:"已保存到当前会话"});
}

function upload(group, slot, label, picture = false) {
  const key = group + "/" + slot;
  const input = el("input", {type: "file", accept: picture ? "image/*,.heic" : null,
    "aria-label": "上传" + label});
  input.addEventListener("change", async () => {
    if (input.files.length) {
      await action(() => post("/api/files/" + key, {}, input.files[0]), "附件已保存");
      input.value = "";
    }
  });
  return el("div", {className: "file-slot"}, el("span", {}, label),
    el("label", {className: "file-button"}, "上传", input),
    el("small", {"data-file": key}, "待上传"));
}

function task0() {
  return [
    heading("task0"),
    panel("读 Jetson 当前参数", lead("读取当前 ROS 节点、从臂在线参数、关节反馈发布者和 URDF 散列。使用不同节点名时，填写后先保存。"),
      field("task0", "node_name", "从臂节点（默认 /follower_gravity_pd）"),
      lead(value("online", "尚未读取在线证据")),
      actions(start("inspect", "读取 ROS 配置"), save("task0", "保存节点名"))),
    panel("填写四项结论", el("div", {className:"fields"},
      field("task0", "zero", "零位存放和开机流程", {area:true, placeholder:"说明来源和自动归位设置"}),
      field("task0", "model", "实际重力模型、质量和质心", {area:true}),
      field("task0", "gains", "当前各关节 kp / kd 和模式", {area:true}),
      field("task0", "effort", "当前 effort 发布者和含义", {area:true})),
      actions(save("task0"))),
    panel("补充证据", upload("task0", "evidence", "启动脚本、节点输出或驱动版本证据")),
  ];
}

function task1() {
  const fields = [
    ["board_mm", "连续 10 个棋盘格总长（mm）"], ["left_g", "左夹爪含紧固件（g）"],
    ["right_g", "右夹爪含紧固件（g）"], ["camera_g", "腕相机和支架（g）"], ["mushroom_g", "菌棒（g）"],
    ["open_mm", "左夹爪全开实测宽度（mm）"], ["closed_mm", "左夹爪全闭实测宽度（mm）"],
  ];
  return [
    heading("task1"),
    panel("填写现场读数", lead("板上量连续 10 格，标称 200 mm。可用备件称腕相机和支架。"),
      el("div", {className: "fields"},
        fields.map(([key, label]) => field("task1", key, label, {numeric:true})),
        field("task1", "open_value", "全开时夹爪反馈读数及单位"),
        field("task1", "closed_value", "全闭时夹爪反馈读数及单位"),
        field("task1", "material", "打印材料"),
        field("task1", "infill", "填充率"),
        field("task1", "bolts", "右侧螺栓规格与长度"),
        field("task1", "notes", "备注", {full:true, area:true})),
      actions(save("task1", "保存读数"))),
    panel("保存安装照片和腕部画面", el("div", {className: "files-grid"},
      task1Photos.map(([slot, name]) => upload("task1", slot, name, true))),
      actions(start("mount", "直接拍左右腕遮挡图", true), lead(value("mount", "0 / 2")))),
  ];
}

function dualPosePanel() {
  const poses = JSON.parse($("calib01-poses").textContent);
  const round = el("select", {"aria-label":"calib_01 参考轮次"},
    el("option", {value:""}, "选择参考轮次"),
    Object.keys(poses).map(key => el("option", {value:key}, "第 " + Number(key.slice(-2)) + " 轮")));
  const label = el("select", {"aria-label":"姿态编号"},
    el("option", {value:""}, "跟随断电前采集编号"),
    Object.keys(poses.round_01).map(key => el("option", {value:key}, key)));
  const result = el("div", {id:"pose-target-values"});
  const move = el("button", {type:"button"}, "双臂回到该姿态");
  const stop = el("button", {type:"button", className:"ghost", disabled:true}, "停止回位");
  const feedback = el("p", {role:"status", "aria-live":"polite"});
  let ticket = null;
  let stopping = false;
  const selectedLabel = () => label.value || (state.job.running && state.job.name === "zero-before"
    ? state.job.prompt?.label : "");
  const call = (action, data = {}) => post("/api/pose", {action, ticket, ...data});
  move.addEventListener("click", async () => {
    const id = round.value, name = selectedLabel(), displayed = poses[id]?.[name];
    if (!displayed || ticket || !connected) return;
    if (!window.confirm("回到 " + id + " / " + name + "？左侧先动，右侧随后，主臂和从臂都会运动。请松开主臂，确认两侧路径畅通、急停在手边。")) return;
    ticket = crypto.randomUUID().replaceAll("-", "");
    stopping = false;
    draw();
    try {
      let result = await call("start", {round:id, label:name, displayed});
      while (result.phase === "moving" || result.phase === "recovering") {
        feedback.textContent = result.message;
        await new Promise(resolve => setTimeout(resolve, 200));
        if (!box.isConnected || document.hidden || selectedLabel() !== name) stopping = true;
        result = await call(stopping ? "stop" : "poll");
      }
      const side = result.side === "right" ? "右" : "左";
      if (result.phase === "failed") {
        feedback.textContent = id + " / " + name + "：" + side + "侧未通过回位核验。"
          + result.message.split("；已停止轨迹并保持")[0]
          + (result.retry_from_hold
            ? "。主从臂停稳且反馈恢复后，可再次点击回位。"
            : "。从臂保持时，可在蘑菇采集控制台用该侧的主臂对齐功能恢复跟随。");
      } else {
        feedback.textContent = id + " / " + name + "：" + result.message;
      }
    } catch (e) {
      try {
        const result = await call("stop");
        feedback.textContent = id + " / " + name + "：" + result.message + "（" + e.message + "）";
      } catch {
        feedback.textContent = id + " / " + name + "：" + e.message + "。未确认到位；请查看两臂保持与释放状态。";
      }
    } finally {
      ticket = null;
      stopping = false;
      draw();
    }
  });
  stop.addEventListener("click", () => {
    stopping = true;
    feedback.textContent = "正在停止回位…";
    call("stop").catch(() => {});
  });
  const draw = () => {
    const currentLabel = state.job.name === "zero-before" && state.job.running
      ? state.job.prompt?.label : "";
    const name = label.value || currentLabel;
    const key = [round.value, name].join("/");
    move.disabled = !!ticket || !connected || !poses[round.value]?.[name];
    stop.disabled = !ticket;
    round.disabled = label.disabled = !!ticket;
    if (result.dataset.key === key) return;
    result.dataset.key = key;
    const pair = poses[round.value]?.[name];
    if (!pair) {
      result.replaceChildren(lead(round.value ? "请选择要查看的姿态，或等待采集提示。" : "先选择 calib_01 参考轮次。"));
      return;
    }
    const angles = side => pair[side].map(q => (q * 180 / Math.PI).toFixed(1) + "°").join("　");
    result.replaceChildren(el("strong", {}, "calib_01 / " + key),
      lead("左臂 J1–J7　", angles("left")), lead("右臂 J1–J7　", angles("right")));
  };
  round.value = sessionStorage.getItem("calib01-reference-round") || "";
  round.addEventListener("change", () => {
    sessionStorage.setItem("calib01-reference-round", round.value);
    draw();
  });
  label.addEventListener("change", draw);
  const box = panel("calib_01 双臂姿态", actions(round, label), result,
    actions(move, stop), feedback,
    lead("按所选轮次的实测角度依次恢复左右侧 J1–J7。回位时请保持页面打开。"));
  box.id = "dual-pose-panel";
  box.addEventListener("pose-update", draw);
  draw();
  return box;
}

function task2() {
  return [
    heading("task2"),
    dualPosePanel(),
    panel("保持同一板位", steps(
      "装好打印夹爪。把板固定，让胸前相机和当前腕部相机能同时看到板。",
      "断电前按 L01–L05、R01–R05 拍 10 帧。两臂停稳至少 1 秒再保存。",
      "按现场流程断电，等 1 分钟再上电。确认开机归位空间，保持板子原位和原零位设置。",
      "重新连接同一会话，复现原编号的 10 个姿态。"),
      lead("断电前 ", value("zero_before", "0 / 10"), "　断电后 ", value("zero_after", "0 / 10")),
      actions(start("zero-before", "拍断电前 10 帧"), start("zero-after", "拍断电后 10 帧", true))),
    panel("日常自检", lead("开工或换夹爪后，左右腕各拍 2 帧，胸前和当前腕部同时看板。"),
      actions(start("daily", "拍 4 帧自检", true))),
  ];
}

function task3() {
  return [
    heading("task3"),
    panel("用遥操保存 20 个实测目标",
      lead("左右各 10 个，顺序为采摘区 5 个、前伸 3 个、收回 2 个。点按钮之后会逐个引导。"),
      actions(start("targets", "开始保存目标"), lead(value("targets", "0 / 20")))),
    panel("确认固定目标走位接口",
      lead("现场接口需要能选单臂、发 J1–J7 绝对角并到位保持 3 秒。试验界面负责提示、打点和录 rosbag。现有 ACT 模型预览的单次点动无法完成这项试验。"),
      field("task3", "interface", "现场接口或版本说明", {area:true}),
      checkBox("task3", "confirmed", "现场负责人已确认该接口支持双侧单臂试验及控制权交接"),
      actions(save("task3", "保存接口确认"))),
    panel("从两个方向做改前基线",
      lead("用现场接口慢速走位。每个目标按提示从偏小、偏大各接近一次，各保持 3 秒。按现场限位与急停流程操作。"),
      actions(start("before", "开始录改前跟踪"), lead(value("before", "0 / 40")))),
  ];
}

function task5() {
  return [
    heading("task5"),
    panel("胸前相机拍夹爪", steps(
      "装好两侧打印夹爪，把板移开。",
      "左夹爪闭合，距胸前相机约 40–60 cm，窄片的尖端和根部清楚入镜。拍 8 帧。",
      "右手四根棒的末端全部露出。拍 6 帧。",
      "每帧换手腕朝向，确认主画面清楚，两臂停稳后保存。"),
      actions(start("tool", "开始 8 + 6 帧采集"), lead(value("tool", "0 / 14")))),
  ];
}

function task4() {
  return [
    heading("task4"),
    panel("记录师兄回传的参数",
      lead("收到质量和质心后，由现场人员更新实际加载的重力模型并重启驱动。保持原 kp、kd 和关节零位。"),
      el("div", {className: "fields"},
        field("task4", "params", "质量、质心及坐标系", {full:true, area:true, placeholder:"左右臂各填，右臂区分空夹具和夹菌棒"}),
        field("task4", "version", "参数版本或修改日期")),
      checkBox("task4", "applied", "现场已应用师兄参数并复核当前加载的模型"),
      checkBox("task4", "accepted", "师兄已确认改后复测通过"),
      actions(save("task4", "保存参数和版本"))),
    panel("附模型文件", el("div", {className:"files-grid"},
      upload("task4", "advisor", "师兄回传的参数文件"),
      upload("task4", "before-config", "改前模型文件"), upload("task4", "after-config", "改后模型文件"))),
    panel("用原 20 个目标复测",
      lead("同样的夹爪和装载条件，同样的目标与两种接近方向。任务单的空载验收是每个关节双向平均误差小于 0.3°。"),
      actions(start("after", "开始录改后跟踪"), lead(value("after", "0 / 40")))),
  ];
}

function task6() {
  const values = data("task6");
  if (!values.points) values.points = {};
  function cell(id, key, label) {
    const point = values.points[id] || (values.points[id] = {});
    const input = el("input", {type: "number", step: "any", min: "0", "aria-label": id + " " + label});
    input.value = point[key] || "";
    input.addEventListener("input", () => { point[key] = input.value; });
    return el("td", {}, input);
  }
  return [
    heading("task6"),
    panel("确认采摘执行程序已可用",
      lead("两个板位各选 4 个分散角点。现场执行程序让左指尖停在每个板角正上方 5 mm。用尺量高度，手机从正上方拍图并读水平偏差。"),
      field("task6", "executor", "执行程序或版本"),
      checkBox("task6", "ready", "现场已确认执行程序和实际夹爪几何可用于验收"),
      actions(save("task6", "保存执行程序信息"))),
    panel("逐个录入 8 个点",
      lead("水平偏差填写距离大小。任务单标准为水平偏差小于 5 mm、高度 2–8 mm。"),
      el("div", {className:"table-shell"}, el("table", {},
        el("thead", {}, el("tr", {}, ["编号","高度（mm）","水平偏差（mm）","俯拍照片","读数判定"].map(title => el("th", {}, title)))),
        el("tbody", {}, pointIds.map(id => el("tr", {}, el("th", {scope:"row"}, id),
          cell(id, "height_mm", "高度"), cell(id, "horizontal_mm", "水平偏差"),
          el("td", {}, upload("task6", id, "俯拍图", true)), el("td", {"data-point":id}, "待填写")))))),
      actions(save("task6", "保存 8 点读数"), lead(value("points", "0 / 8")))),
    panel("上传日志", upload("task6", "log", "执行日志或日志 ZIP")),
  ];
}

function exportScreen() {
  return [
    heading("export"),
    panel("查看回传清单", lead("ZIP 包含已保存的表单、附件、拍摄数据、内参、rosbag 和任务状态。第一趟可以先交已完成的部分，回传清单会标出待补项。"),
      el("div", {className: "flow-rows"}, sections.filter(row => row[3] !== "").map(([key,title,,number]) =>
        el("div", {className: "flow-row"}, el("span", {className:"row-code"}, "任务 " + number),
          el("strong", {}, title), el("span", {"data-status":key}))))),
    panel("生成给师兄的 ZIP", lead("生成后下载一个 ZIP，由现场人员转发。"),
      actions(button("生成回传 ZIP", () => post("/api/export")), el("a", {id: "download", className:"button ghost", href:"/api/download", hidden:true}, "下载 ZIP")),
      lead(value("export", ""))),
  ];
}

const screens = {home, task0, task1, task2, task3, task4, task5, task6, export: exportScreen};

function screen() {
  $("screen").replaceChildren(...screens[current]());
  paintState();
}

function paintState() {
  $("connection").textContent = connected ? "工作台在线" : "连接中断";
  $("connection").className = "pill " + (connected ? "good" : "pending");
  const counts = state.counts;
  $("dual-pose-panel")?.dispatchEvent(new Event("pose-update"));
  const currentCheck = $("home-check");
  if (currentCheck) {
    currentCheck.replaceChildren(state.check.passed ? badge("已通过", true) :
      badge(state.check.utc ? "检查未通过" : "尚未实测"));
  }
  const live = {
    session: state.session || "等待连接",
    mount: (counts.task1_wrist || 0) + " / 2",
    zero_before: (counts.task2_before || 0) + " / 10",
    zero_after: (counts.task2_after || 0) + " / 10",
    zero: ((counts.task2_before || 0) + (counts.task2_after || 0)) + " / 20",
    tool: (counts.task5_tool || 0) + " / 14",
    targets: (state.targets || 0) + " / 20",
    before: (state.trials_before || 0) + " / 40",
    after: (state.trials_after || 0) + " / 40",
    points: Object.keys(state.points || {}).length + " / 8",
    online: state.online.complete ? "已保存在线参数、模型散列和反馈发布者" :
      (state.online.utc ? ("已保存命令输出，待核对 " + (state.online.missing || ["旧版检查结果"]).join("、")) : "尚未读取在线证据"),
    export: state.exporting ? "正在生成 ZIP…" : (state.export_error || state.delivery || ""),
  };
  for (const entry of document.querySelectorAll("[data-live]")) entry.textContent = live[entry.dataset.live] || "";
  for (const entry of document.querySelectorAll("[data-status]")) {
    entry.replaceChildren(badge(state.status[entry.dataset.status], done(entry.dataset.status)));
  }
  for (const entry of document.querySelectorAll("[data-nav-status]")) entry.classList.toggle("done", done(entry.dataset.navStatus));
  for (const entry of document.querySelectorAll("[data-file]")) {
    const [group, slot] = entry.dataset.file.split("/");
    entry.textContent = (state.files[group]?.[slot] || []).join("、") || "待上传";
  }
  for (const entry of document.querySelectorAll("[data-point]")) {
    const result = state.points?.[entry.dataset.point];
    entry.textContent = result ? (result.within_spec ? "读数达标" : "读数超出要求") : "待填写";
  }
  for (const trigger of document.querySelectorAll("[data-job]")) {
    const name = trigger.dataset.job;
    const needsJOG = name === "before" || name === "after";
    const interfaceReady = state.forms.task3?.confirmed && state.forms.task3?.interface?.trim();
    const applied = state.forms.task4?.applied && state.forms.task4?.params?.trim();
    trigger.disabled = !connected || state.exporting || state.job.running || (needsJOG && !interfaceReady)
      || (name === "after" && !applied) || (name === "zero-after" && counts.task2_before !== 10);
  }
  const download = $("download");
  if (download) download.hidden = !state.delivery;
  renderOperation();
}

function renderOperation() {
  const job = state.job;
  $("operation").hidden = !job.name;
  if (!job.name) return;
  $("job-title").textContent = job.title;
  $("stop-button").hidden = !job.running;
  $("job-warning").hidden = !job.warning;
  $("job-warning").textContent = job.warning || "";
  $("logs").textContent = (state.logs || []).join("\n");
  $("cameras").hidden = !state.preview_active;
  const prompt = job.prompt;
  for (const card of $("cameras").children) {
    card.classList.toggle("selected", card.dataset.camera === prompt?.role ||
      !!prompt?.board_roles?.includes(card.dataset.camera));
  }
  const key = prompt ? prompt.id : (job.countdown ? "timer" + job.countdown.id :
    [job.name, job.running, job.exit_code, job.ready?.mode].join("-"));
  if (key !== promptKey) {
    promptKey = key;
    const target = $("prompt");
    target.replaceChildren();
    if (prompt) {
      const labels = {capture:"保存这一帧",save_target:"保存实测目标",approach:"标记开始",
                      hold:"目标已下达，开始 3 秒计时",skip_reason:"保存跳过原因",interface:"确认入口，开始录包"};
      const hints = {
        interface: "确认现场固定目标接口，开始录制 rosbag。",
        skip_reason: "填写本方向的跳过理由。",
        hold: "用现场接口到偏置位，再缓慢回到目标。目标指令下达后，点下方按钮计时。",
        approach: "准备从" + (prompt.direction === "minus" ? "目标 − 3°" : "目标 + 3°")
          + "接近。点「标记开始」，然后用现场接口走位。",
      };
      target.append(lead(hints[prompt.action] || prompt.text.replace("，回车保存目标，q 退出", "后点「保存实测目标」")));
      if (prompt.angles) {
        target.append(el("div", {className:"motion-angles"}, prompt.angles.map((angle,index) =>
          el("span", {}, "J" + (index + 1), el("br"), angle + "°"))));
      }
      const input = ["approach", "hold", "skip_reason", "interface"].includes(prompt.action)
        ? el("input", {type:"text", "aria-label":"备注", maxlength:500,
          placeholder:prompt.action === "interface" ? "填写现场固定目标入口" : "填写备注或限位例外"}) : null;
      if (input) {
        if (prompt.action === "interface") input.value = state.forms.task3?.interface || "";
        target.append(input);
      }
      const next = button(labels[prompt.action] || "继续",
        () => post("/api/reply", {id:prompt.id, value:input?.value || ""}));
      const skip = prompt.action === "approach" ? button("跳过这一方向",
        () => post("/api/reply", {id:prompt.id, skip:true}), {secondary:true}) : null;
      target.append(actions(next, skip));
    } else if (job.countdown) {
      timerBegan = performance.now();
      target.append(el("p",{id:"timer","aria-live":"polite"}, "保持目标位置"));
    } else if (job.running) {
      target.append(lead(job.ready ? "正在保存或等待下一项…" : "正在启动并检查输入…"));
    } else {
      target.append(lead(job.exit_code === 0 ? (job.name === "check" ? "设备检查通过。" :
        "操作已结束。已保存的结果可在对应任务或回传清单查看。") :
        "操作已结束。请查看运行日志。此前完成写入的数据仍可使用。"));
    }
  }
  const timer = $("timer");
  if (timer && job.countdown) {
    const seconds = Math.max(0, job.countdown.seconds - (performance.now() - timerBegan) / 1000);
    timer.textContent = seconds ? "保持目标位置  " + seconds.toFixed(1) + " 秒" : "正在保存本次保持记录…";
  }
}

function updatePreviews() {
  if (!state.preview_active || previewBusy) return;
  previewBusy = true;
  const updates = cameras.map(async ([key]) => {
    const img = $("preview-" + key);
    try {
      const response = await fetch("/api/preview/" + key, {cache:"no-store"});
      if (!response.ok) {
        img.hidden = true;
        return;
      }
      const previous = img.src;
      img.src = URL.createObjectURL(await response.blob());
      img.hidden = false;
      if (previous.startsWith("blob:")) URL.revokeObjectURL(previous);
    } catch {
      img.hidden = true;
    }
  });
  Promise.allSettled(updates).then(() => { previewBusy = false; });
}

function route() {
  const name = location.hash.slice(1);
  current = Object.hasOwn(screens, name) ? name : "home";
  nav();
  screen();
  window.scrollTo(0,0);
}

for (const [key, label] of cameras) {
  $("cameras").append(el("div", {className:"camera", "data-camera":key},
    el("div", {className:"frame"}, "等待相机画面",
      el("img",{id:"preview-"+key, alt:label+" 实时预览", hidden:true})),
    el("div", {className:"camera-label"}, label, "RGB")));
}
$("stop-button").addEventListener("click", () => action(() => post("/api/stop"), "正在结束记录并保存已写入的数据"));
window.addEventListener("hashchange", route);
refresh().then(() => { route(); setInterval(refresh, 650); setInterval(updatePreviews, 210); });
