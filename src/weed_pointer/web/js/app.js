'use strict';

const state = {
  oppositeCourt: false,
  // Keys are canonical physical coordinates: "area_id:cell_id".
  // cell_id is row-major in a 3-row x 5-column grid (0..14).
  selected: new Set(),
  diceFaces: {
    left_face: null,
    right_face: null,
  },
};

const upperHalf = document.getElementById('upper-half');
const lowerHalf = document.getElementById('lower-half');
const oppositeButton = document.getElementById('opposite-button');
const connectionStatus = document.getElementById('connection-status');
const selectionCount = document.getElementById('selection-count');
const sendStatus = document.getElementById('send-status');
const leftDiceButtons = document.getElementById('left-dice-buttons');
const rightDiceButtons = document.getElementById('right-dice-buttons');
const diceSendStatus = document.getElementById('dice-send-status');

let sendQueue = Promise.resolve();
let diceSendQueue = Promise.resolve();

const NORMAL_UPPER = [12, 11, 10, 9, 8, 7];
const NORMAL_LOWER = [6, 5, 4, 3, 2, 1];
const GRID_ROWS = 3;
const GRID_COLUMNS = 5;
const DIE_PIP_POSITIONS = {
  1: [[2, 2]],
  2: [[1, 3], [3, 1]],
  3: [[1, 3], [2, 2], [3, 1]],
  4: [[1, 1], [1, 3], [3, 1], [3, 3]],
  5: [[1, 1], [1, 3], [2, 2], [3, 1], [3, 3]],
  6: [[1, 1], [2, 1], [3, 1], [1, 3], [2, 3], [3, 3]],
};

function makeDiceButton(side, face) {
  const button = document.createElement('button');
  button.type = 'button';
  button.className = 'dice-face-button';
  button.setAttribute(
    'aria-label',
    (side === 'left_face' ? '左面 ' : '右面 ') + face
  );

  const pips = document.createElement('span');
  pips.className = 'dice-pips';
  pips.setAttribute('aria-hidden', 'true');

  DIE_PIP_POSITIONS[face].forEach(function (position) {
    const pip = document.createElement('span');
    pip.className = 'dice-pip';
    pip.style.gridRow = String(position[0]);
    pip.style.gridColumn = String(position[1]);
    pips.appendChild(pip);
  });

  button.appendChild(pips);
  button.addEventListener('click', function () {
    // Re-selecting the current face resends the complete pair when available.
    if (state.diceFaces[side] === face) {
      if (state.diceFaces.left_face !== null &&
          state.diceFaces.right_face !== null) {
        enqueueDiceFacesSave();
      }
      return;
    }

    state.diceFaces[side] = face;
    renderDiceFaces();
    enqueueDiceFacesSave();
  });

  return button;
}

function renderDiceGroup(container, side) {
  container.replaceChildren();
  for (let face = 1; face <= 6; face += 1) {
    const button = makeDiceButton(side, face);
    const selected = state.diceFaces[side] === face;
    button.classList.toggle('selected', selected);
    button.setAttribute('aria-pressed', selected ? 'true' : 'false');
    container.appendChild(button);
  }
}

function renderDiceFaces() {
  renderDiceGroup(leftDiceButtons, 'left_face');
  renderDiceGroup(rightDiceButtons, 'right_face');
}

function mirroredAreaId(areaId) {
  return areaId <= 6 ? areaId + 6 : areaId - 6;
}

function visibleToPhysical(areaId, visibleRow, visibleColumn) {
  const physicalAreaId = state.oppositeCourt
    ? mirroredAreaId(areaId)
    : areaId;
  const physicalRow = state.oppositeCourt
    ? GRID_ROWS - 1 - visibleRow
    : visibleRow;

  return {
    areaId: physicalAreaId,
    cellId: physicalRow * GRID_COLUMNS + visibleColumn,
  };
}

function makeNumberRow(areaIds) {
  const numberRow = document.createElement('div');
  numberRow.className = 'number-row';
  numberRow.setAttribute('aria-label', '領域番号');

  areaIds.forEach(function (areaId) {
    const label = document.createElement('div');
    label.className = 'area-label';
    label.textContent = String(areaId);
    numberRow.appendChild(label);
  });

  return numberRow;
}

function makeAreaGrid(areaId) {
  const areaGrid = document.createElement('div');
  areaGrid.className = 'area-grid';
  areaGrid.setAttribute('role', 'group');
  areaGrid.setAttribute('aria-label', '領域' + areaId + 'の3行5列マス');

  for (let row = 0; row < GRID_ROWS; row += 1) {
    for (let column = 0; column < GRID_COLUMNS; column += 1) {
      const coordinate = visibleToPhysical(areaId, row, column);
      const key = coordinate.areaId + ':' + coordinate.cellId;
      const isSelected = state.selected.has(key);
      const button = document.createElement('button');

      button.type = 'button';
      button.className = 'cell' + (isSelected ? ' selected' : '');
      button.setAttribute(
        'aria-label',
        '領域' + areaId + '、' + (row + 1) + '行' + (column + 1) + '列'
      );
      button.setAttribute('aria-pressed', isSelected ? 'true' : 'false');

      button.addEventListener('click', function () {
        if (state.selected.has(key)) {
          state.selected.delete(key);
          sendStatus.className = 'send-status';
          sendStatus.textContent = '選択を解除しました';
        } else {
          if (state.selected.size >= 3) {
            sendStatus.className = 'send-status error';
            sendStatus.textContent = '選択できるマスは最大3つです。選択中のマスを解除してください。';
            return;
          }
          state.selected.add(key);
        }
        render();
        enqueueSelectionSend();
      });

      areaGrid.appendChild(button);
    }
  }

  return areaGrid;
}

function makeCellsRow(areaIds) {
  const cellsRow = document.createElement('div');
  cellsRow.className = 'cells-row';

  areaIds.forEach(function (areaId) {
    const areaBlock = document.createElement('section');
    areaBlock.className = 'area-block';
    areaBlock.appendChild(makeAreaGrid(areaId));
    cellsRow.appendChild(areaBlock);
  });

  return cellsRow;
}

function makeHalf(container, areaIds) {
  container.className = 'court-half';
  container.replaceChildren();

  const numberRow = makeNumberRow(areaIds);
  const cellsRow = makeCellsRow(areaIds);

  if (state.oppositeCourt) {
    container.classList.add('labels-bottom');
    numberRow.classList.add('upside-down');
    container.append(cellsRow, numberRow);
  } else {
    container.append(numberRow, cellsRow);
  }
}

function render() {
  let upperAreas = NORMAL_UPPER;
  let lowerAreas = NORMAL_LOWER;

  if (state.oppositeCourt) {
    upperAreas = NORMAL_LOWER;
    lowerAreas = NORMAL_UPPER;
  }

  makeHalf(upperHalf, upperAreas);
  makeHalf(lowerHalf, lowerAreas);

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

function enqueueDiceFacesSave() {
  const snapshot = {
    left_face: state.diceFaces.left_face,
    right_face: state.diceFaces.right_face,
  };

  diceSendQueue = diceSendQueue
    .catch(function () { /* Keep later dice selections sendable after failure. */ })
    .then(function () { return saveDiceFaces(snapshot); });
}

async function saveDiceFaces(snapshot) {
  diceSendStatus.className = 'dice-send-status';
  diceSendStatus.textContent = '選択状態をPCに保存中...';

  try {
    const response = await fetch('/api/dice_faces', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify(snapshot),
    });
    const result = await response.json();

    if (!response.ok) {
      throw new Error(result.detail || 'サイコロの選択保存・送信に失敗しました。');
    }

    if (result.sent) {
      diceSendStatus.className = 'dice-send-status success';
      diceSendStatus.textContent =
        '送信済み（左面: ' + snapshot.left_face +
        '、右面: ' + snapshot.right_face + '）';
    } else {
      diceSendStatus.className = 'dice-send-status';
      diceSendStatus.textContent =
        'PCに保存済み。もう一方の面を選択してください。';
    }
  } catch (error) {
    diceSendStatus.className = 'dice-send-status error';
    diceSendStatus.textContent = 'サイコロ送信失敗: ' + error.message;
  }
}

async function restoreDiceFaces() {
  try {
    const response = await fetch('/api/dice_faces', { cache: 'no-store' });
    if (!response.ok) {
      throw new Error('dice faces API error');
    }
    const saved = await response.json();

    ['left_face', 'right_face'].forEach(function (side) {
      const face = saved[side];
      state.diceFaces[side] =
        Number.isInteger(face) && face >= 1 && face <= 6 ? face : null;
    });

    renderDiceFaces();
    if (state.diceFaces.left_face !== null &&
        state.diceFaces.right_face !== null) {
      diceSendStatus.textContent =
        '保存済み（左面: ' + state.diceFaces.left_face +
        '、右面: ' + state.diceFaces.right_face + '）';
    } else if (state.diceFaces.left_face !== null ||
               state.diceFaces.right_face !== null) {
      diceSendStatus.textContent = '保存済み。もう一方の面を選択してください。';
    }
  } catch (error) {
    diceSendStatus.className = 'dice-send-status error';
    diceSendStatus.textContent =
      'サイコロの選択状態を取得できませんでした: ' + error.message;
  }
}

async function refreshConnectionStatus() {
  try {
    const response = await fetch('/api/status', { cache: 'no-store' });
    if (!response.ok) {
      throw new Error('status API error');
    }
    const status = await response.json();

    const courtState = status.ros_service_available ? '接続中' : '待機中';
    const diceState = status.dice_service_available ? '接続中' : '待機中';
    connectionStatus.textContent =
      'マス: ' + courtState + ' / サイコロ: ' + diceState;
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
renderDiceFaces();
Promise.all([restoreSelection(), restoreDiceFaces()]).then(function () {
  refreshConnectionStatus();
});
window.setInterval(refreshConnectionStatus, 2000);
