/*
 * skunk-mimic Web GUI 共通の小道具。<script src="/_gui/gui.js"></script> で読み込むと gui が使える。
 *
 *   gui.$(id)                           document.getElementById
 *   await gui.post(url, body)           JSON を POST して応答 (JSON) を返す。
 *                                       届かない・拒否された ({ok:false} や 4xx) ときは Error (message = 理由)
 *   await gui.get(url)                  JSON を GET (失敗時は同じく Error)
 *   gui.poll(url, ms, onData, onError)  ms ごとに GET して onData(json)。取得に失敗したら onError(e)
 *   gui.estop(button, send, {esc})      緊急停止: ボタンのクリック (esc: true なら Esc キーでも) で send() を呼ぶ。
 *                                       停止指令が届かなかったら、ボタン自体を点滅させて理由を出す
 *   gui.estopOn(port)                   別ポートの GUI ノードに全軸サーボ OFF を送る send() を作る
 *                                       (状態機械を操作するノードは 1 つだけなので、他のページはそこへ頼む)
 */
"use strict";

const gui = (() => {
  const $ = id => document.getElementById(id);

  async function request(url, options) {
    let response;
    try {
      response = await fetch(url, options);
    } catch (e) {
      throw new Error("GUI サーバに届きません");
    }
    let json = null;
    try { json = await response.json(); } catch (e) { /* JSON でない応答 */ }
    if (!response.ok || (json && json.ok === false)) {
      throw new Error((json && json.error) || `HTTP ${response.status}`);
    }
    return json;
  }

  const post = (url, body = {}) => request(url, {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });

  const get = url => request(url);

  function poll(url, ms, onData, onError) {
    let busy = false;   // 前の取得が終わっていなければ飛ばす (サーバが遅いときに溜めない)
    const tick = async () => {
      if (busy) return;
      busy = true;
      let data;
      try {
        data = await get(url);
      } catch (e) {
        busy = false;
        if (onError) onError(e);
        return;
      }
      busy = false;
      onData(data);
    };
    tick();
    return setInterval(tick, ms);
  }

  function estop(button, send, { esc = false } = {}) {
    const label = button.textContent;
    const fire = async () => {
      try {
        await send();
        button.classList.remove("failed");
        button.textContent = label;
      } catch (e) {
        // 止まっていない可能性がある。小さなエラー欄ではなくボタンで知らせる
        button.classList.add("failed");
        button.textContent = `${label} — 届いていません (${e.message})`;
      }
    };
    button.addEventListener("click", fire);
    if (esc) document.addEventListener("keydown", e => { if (e.key === "Escape") fire(); });
    return fire;
  }

  const estopOn = port => () => post(`http://${location.hostname}:${port}/cmd`, { cmd: "servo_off" });

  return { $, post, get, poll, estop, estopOn };
})();
