'use strict';

const state = {
  oppositeCourt: false,
  // Keys are canonical physical coordinates: "area_id:cell_row".
  selected: new Set(),
};

const upperHalf = document.getElementById('upper-half');
const lowerHalf = document.getElementById('lower-half');
const oppositeButton = document.getElementById('opposite-button');
const connectionStatus = document.getElementById('connection-status');
const selectionCount = document.getElementById('selection-count');
const sendStatus = document.getElementById('send-status');

let sendQueue = Promise.resolve();

const NORMAL_UPPER = [12, 11, 10, 9, 8, 7];
const NORMAL_LOWER = [6, 5, 4, 3, 2, 1];

function mirroredAreaId(areaId) {
  return areaId <= 6 ? areaId + 6 : areaId - 6;
}

function visibleToPhysical(areaId, visibleCellRow) {
  if (!state.oppositeCourt) {
    return { areaId: areaId, cellId: visibleCellRow };
  }
  return {
    areaId: mirroredAreaId(areaId),
    cellId: 2 - visibleCellRow,
  };
}

function makeHalf(container, areaIds, offset) {
  container.className = 'court-half' + (offset ? ' offset' : '');
  container.replaceChildren();

  const numberRow = document.createElement('div');
  numberRow.className = 'number-row';
  numberRow.setAttribute('aria-label', '領域番号');

  areaIds.forEach(function (areaId) {
    const label = document.createElement('div');
    label.className = 'area-label';
    label.textContent = String(areaId);
    numberRow.appendChild(label);
  });

  const grid = document.createElement('div');
  grid.className = 'cell-grid';
  grid.setAttribute('role', 'group');
  grid.setAttribute('aria-label', '3行6列の選択マス');

  for (let row = 0; row < 3; row += 1) {
    for (let column = 0; column < 6; column += 1) {
      const areaId = areaIds[column];
      const coordinate = visibleToPhysical(areaId, row);
      const key = coordinate.areaId + ':' + coordinate.cellId;
      const button = document.createElement('button');

      button.type = 'button';
      button.className = 'cell' + (state.selected.has(key) ? ' selected' : '');
      button.setAttribute(
        'aria-label',
        '領域' + areaId + '、縦' + (row + 1) + '段目'
      );
      button.setAttribute('aria-pressed', state.selected.has(key) ? 'true' : 'false');

      button.addEventListener('click', function () {
        if (state.selected.has(key)) {
          state.selected.delete(key);
        } else {
          state.selected.add(key);
        }
        render();
        enqueueSelectionSend();
      });

      grid.appendChild(button);
    }
  }

  container.append(numberRow, grid);
}

function render() {
  let upperAreas;
  let lowerAreas;
  let upperOffset;
  let lowerOffset;

  if (state.oppositeCourt) {
    // A vertical mirror swaps the two halves and their horizontal offsets.
    upperAreas = NORMAL_LOWER;
    lowerAreas = NORMAL_UPPER;
    upperOffset = true;
    lowerOffset = false;
  } else {
    upperAreas = NORMAL_UPPER;
    lowerAreas = NORMAL_LOWER;
    upperOffset = false;
    lowerOffset = true;
  }

  makeHalf(upperHalf, upperAreas, upperOffset);
  makeHalf(lowerHalf, lowerAreas, lowerOffset);

  oppositeButton.setAttribute('aria-pressed', state.oppositeCourt ? 'true' : 'false');
  selectionCount.textContent = '選択中: ' + state.selected.size + 'マス';
}

function makeSelectionSnapshot() {
  const pairs = Array.from(state.selected).map(function (key) {
    const parts = key.split(':');
    return {
      areaId: Number(parts[0]),
      cellId: Number(parts[1]),
    };
  });

  pairs.sort(function (a, b) {
    return a.areaId - b.areaId || a.cellId - b.cellId;
  });

  return {
    opposite_court: state.oppositeCourt,
    selected_area_ids: pairs.map(function (pair) { return pair.areaId; }),
    selected_cell_ids: pairs.map(function (pair) { return pair.cellId; }),
  };
}

function enqueueSelectionSend() {
  const snapshot = makeSelectionSnapshot();
  sendQueue = sendQueue
    .catch(function () { /* Keep later taps sendable after a previous failure. */ })
    .then(function () { return sendSelection(snapshot); });
}

async function sendSelection(snapshot) {
  sendStatus.className = 'send-status';
  sendStatus.textContent = 'ROS 2へ送信中...';

  try {
    const response = await fetch('/api/selection', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(snapshot),
    });
    const result = await response.json();

    if (!response.ok) {
      throw new Error(result.detail || 'ROS 2への送信に失敗しました。');
    }

    sendStatus.className = 'send-status success';
    sendStatus.textContent = '送信済み（' + result.selected_count + 'マス）';
  } catch (error) {
    sendStatus.className = 'send-status error';
    sendStatus.textContent = '送信失敗: ' + error.message;
  }
}

async function refreshConnectionStatus() {
  try {
    const response = await fetch('/api/status', { cache: 'no-store' });
    if (!response.ok) {
      throw new Error('status API error');
    }
    const status = await response.json();

    if (status.ros_service_available) {
      connectionStatus.textContent = 'ROS 2 Service接続中: ' + status.service_name;
    } else {
      connectionStatus.textContent = 'ROS 2 Service待機中: ' + status.service_name;
    }
  } catch (error) {
    connectionStatus.textContent = 'PCとの通信が切断されています';
  }
}

async function restoreSelection() {
  try {
    const response = await fetch('/api/selection', { cache: 'no-store' });
    if (!response.ok) {
      return;
    }
    const saved = await response.json();

    state.oppositeCourt = Boolean(saved.opposite_court);
    state.selected.clear();

    const areaIds = saved.selected_area_ids || [];
    const cellIds = saved.selected_cell_ids || [];
    const count = Math.min(areaIds.length, cellIds.length);

    for (let index = 0; index < count; index += 1) {
      state.selected.add(Number(areaIds[index]) + ':' + Number(cellIds[index]));
    }
    render();
  } catch (error) {
    sendStatus.className = 'send-status error';
    sendStatus.textContent = '選択状態を取得できませんでした: ' + error.message;
  }
}

oppositeButton.addEventListener('click', function () {
  state.oppositeCourt = !state.oppositeCourt;
  render();
  enqueueSelectionSend();
});

render();
restoreSelection().then(function () {
  refreshConnectionStatus();
});
window.setInterval(refreshConnectionStatus, 2000);
