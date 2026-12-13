// Run with Node.js: node test/ui_status_test.cjs
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const vm = require('node:vm');
const html = fs.readFileSync(path.join(__dirname, '../docs/index.html'), 'utf8');
const script = html.match(/<script>([\s\S]*?)<\/script>/)[1];
const elements = new Map();
const documentEvents = new Map();
for (const match of html.matchAll(/id="([^"]+)"/g)) {
    elements.set(match[1], { innerText: '', value: '', style: {}, addEventListener() {}, setAttribute(name, value) { this[name] = value; } });
}
const buttons = Array.from({ length: 2 }, () => ({ disabled: false, hasAttribute: () => false }));
let timerSequence = 0;
const pendingTimers = new Map();
// Keep the cosmetic 30-second feedback timer separate from command deadlines.
const feedbackTimers = new Map();
const intervals = new Map();
const context = vm.createContext({
    document: {
        getElementById: id => elements.get(id),
        querySelector: () => ({style: {}}),
        querySelectorAll: () => buttons,
        visibilityState: 'visible',
        addEventListener(type, callback) { documentEvents.set(type, callback); }
    },
    window: { addEventListener() {}, scrollTo() {} },
    TextEncoder, TextDecoder, Date, console,
    alert: () => { throw new Error('Command feedback must not block the UI'); },
    confirm: () => true,
    setTimeout: (callback, delay) => {
        const id = ++timerSequence;
        (delay === 30000 ? feedbackTimers : pendingTimers).set(id, { callback, delay });
        return id;
    },
    clearTimeout: id => { pendingTimers.delete(id); feedbackTimers.delete(id); },
    setInterval: (callback, delay) => {
        const id = ++timerSequence;
        intervals.set(id, { callback, delay });
        return id;
    },
    clearInterval: id => intervals.delete(id)
});
vm.runInContext(script, context);
assert.equal([...intervals.values()].filter(timer => timer.delay === 1000).length, 1, 'The periodic sensor age timer must be registered');
const run = code => vm.runInContext(code, context);
const value = id => elements.get(id).innerText;
const packet = fields => context.handleStatusUpdate({ target: { value: new TextEncoder().encode(fields.join(',')) } });
const flushWrites = async () => { for (let i = 0; i < 8; i++) await Promise.resolve(); };
const acknowledge = async command => { await flushWrites(); packet(['ACK', command]); };
const normal = ['R', '10', '30', '1', '2', '600', '60', '10', '15', '4', '0', '1', '1', '0', '-1', '1', '0', '0', '300', '3', '27', '600', '-1', '0', '-1', '0', '2', '0', '1', '0', '0', '0', '0', '0', '2'];
packet(normal);
assert.equal(value('rTemp'), '10.0');
assert.equal(value('dTemp'), '30.0');
assert.equal(value('controlMode'), '通常制御');
assert.equal(value('remainTime'), '10分 0秒');
assert.equal(value('fallbackRemain'), '--');
assert.equal(value('cooldownRemain'), '待機なし');
assert.equal(value('autoDuctValue'), '室温＋4.0℃');
assert.equal(value('autoSecondsValue'), '5分');
assert.equal(value('autoAttemptsValue'), '3回');
assert.equal(value('autoCooldownValue'), '10分 0秒');
assert.equal(value('autoStartupDownValue'), '2回');
assert.equal(elements.get('otaStartBtn').disabled, true);
assert.match(value('autoStartReason'), /BLE接続/);
assert.match(value('manualOnReason'), /BLE接続/);
assert.equal(elements.get('manualOnBtn').disabled, true);
assert.equal(value('liveStartupDown'), 'なし');
const newSample = [...normal]; newSample[1] = '31.5'; newSample[2] = '33'; newSample[10] = '58'; newSample[27] = '7';
packet(newSample);
assert.equal(value('liveStartupDown'), '残り 7回');
run('historySnapshotAt = Date.now(); historyPoints = [{age:120,room:22,duct:23},{age:0,room:24,duct:25}];');
const graph = run('graphDisplayPoints()');
assert.equal(graph.length, 2);
assert.equal(graph.at(-1).room, 31.5);
assert.equal(graph.at(-1).duct, 33);
assert(graph.at(-1).age >= 54 && graph.at(-1).age <= 62);
run('historyPoints = []; latestGraphPoint = null;');
packet(normal);
assert.equal(value('liveHeater'), '運転中(ON)');
assert.equal(value('liveCooldown'), '待機なし');
assert.equal(elements.get('releaseCooldownBtn').hidden, true);
const periodicStatus = [...normal, '1', '1', '30', '15', '15', '900', '1', '29', '30'];
periodicStatus[4] = '4'; periodicStatus[13] = '4';
packet(periodicStatus);
assert.equal(value('operationMode'), '周期運転（センサー異常から移行）');
assert.equal(value('controlMode'), '周期運転（センサー非依存）');
assert.equal(value('heaterState'), '周期運転ON指令中（燃焼未確認）');
assert.equal(value('periodicSwitch'), '15分 0秒');
assert.equal(value('autoModeValue'), '周期運転');
assert.equal(elements.get('setMode').value, '1');
assert.equal(elements.get('setCycle').value, '30');
assert.equal(elements.get('setPeriodicOn').value, '15');
assert.equal(elements.get('setSensorFallback').value, '1');
const delayedStatus = [...periodicStatus, '1', '300'];
delayedStatus[3] = '0'; delayedStatus[4] = '0'; delayedStatus[43] = '31';
packet(delayedStatus);
assert.equal(run('autoStartDelaySupported'), true);
assert.equal(run('autoStartScheduled'), true);
assert.equal(value('autoState'), '開始待機中（残り 5分 0秒）');
assert.equal(elements.get('autoStartDelay').disabled, true, 'Disconnected controls remain disabled');
packet(periodicStatus);
assert.match(html, /<select id="setCycle"[\s\S]*value="25"[\s\S]*value="180"/);
assert.match(elements.get('setPeriodicOn').innerHTML, /value="15"/);
assert.equal(elements.get('periodicFallbackRow').hidden, false);
run("switchPanel('operation')");
assert.equal(elements.get('operationHeader').hidden, false);
assert.equal(elements.get('autoPanel').hidden, false);
assert.equal(elements.get('manualPanel').hidden, true);
run("switchOperationView('manual')");
assert.equal(elements.get('manualPanel').hidden, false);
assert.equal(elements.get('autoPanel').hidden, true);
run("switchOperationView('auto'); switchPanel('status')");
packet(normal);
const waitingCooldown = [...normal]; waitingCooldown[2] = '10'; waitingCooldown[3] = '0'; waitingCooldown[4] = '0'; waitingCooldown[17] = '90'; waitingCooldown[25] = '1';
packet(waitingCooldown);
assert.equal(value('liveHeater'), '再点火待機中');
assert.equal(value('liveCooldown'), '1分 30秒');
assert.equal(elements.get('releaseCooldownBtn').disabled, false);
const retrying = [...normal]; retrying[4] = '1'; retrying[22] = '45';
packet(retrying);
assert.equal(value('liveRetry'), '0分 45秒');
packet(normal);
const operationHtml = html.split('id="autoPanel"')[1].split('id="sensorPanel"')[0];
const settingsHtml = html.split('id="sensorPanel"')[1].split('<nav')[0];
assert(operationHtml.includes('autoStartBtn'));
assert(operationHtml.includes('autoReleaseBtn'));
assert(operationHtml.includes('autoStartDelay'));
assert(!operationHtml.includes('id="setDur"'));
assert(!operationHtml.includes('id="setCycle"'));
assert(settingsHtml.includes('id="setDur"'));
assert(settingsHtml.includes('id="selDur"'));
assert(settingsHtml.includes('<select id="setCycle"'));
assert(settingsHtml.includes('<select id="setPeriodicOn"'));
assert(settingsHtml.includes('<select id="setCooldown"'));
assert(!settingsHtml.includes('<input type="number" id="setCycle"'));
assert(!settingsHtml.includes('<input type="number" id="setPeriodicOn"'));
assert.equal(run('autoConfigValid([10, 15, 4, 300, 3, 0, 2, 1, 30, 15, 0])'), true);
assert(html.includes('id="operationTab"'));
assert(!html.includes('id="manualTab"'));
assert(!html.includes('id="autoTab"'));
for (const id of ['selOn', 'selOff', 'selDuct']) assert(!html.includes(id), 'Removed dropdown: ' + id);
assert(settingsHtml.includes('class="compact-auto-settings"'));
for (const id of ['setOn','setOff','setDuct','setIgnSec','setIgnMax','setCooldown','setStartupDown']) {
    assert(settingsHtml.includes('id="' + id + '"'));
}

const roomBad = [...normal];
roomBad[1] = 'nan'; roomBad[11] = '0'; roomBad[13] = '1'; roomBad[14] = '1800';
packet(roomBad);
assert.equal(value('rTemp'), '--');
assert.match(value('roomSensorStatus'), /取得不可/);
assert.match(value('espnowStatus'), /センサー異常/);
assert.equal(value('fallbackRemain'), '30分 0秒');

const ductBad = [...normal];
ductBad[2] = 'nan'; ductBad[12] = '0'; ductBad[13] = '2'; ductBad[4] = '3'; ductBad[15] = '3';
packet(ductBad);
assert.equal(value('dTemp'), '--');
assert.equal(value('heaterState'), '点火未確認');
assert.equal(value('ignitionAttempts'), '3 / 3回');
assert(!value('controlMode').includes('点火未確認'));
ductBad[4] = '2';
packet(ductBad);
assert.equal(value('heaterState'), '運転中(ON)');

const stopped = [...roomBad];
stopped[2] = 'nan'; stopped[12] = '0'; stopped[13] = '3'; stopped[16] = '3'; stopped[3] = '0';
packet(stopped);
assert.match(value('stopReason'), /両センサー/);
assert.equal(value('remainTime'), '--');
for (const [reason, pattern] of [['6', /30分経過/], ['7', /OFF設定温度/]]) {
    stopped[16] = reason;
    packet(stopped);
    assert.match(value('stopReason'), pattern);
}

const configured = [...normal]; configured[18] = '90'; configured[19] = '2';
packet(configured);
assert.equal(value('ignitionAttempts'), '1 / 2回');
assert.equal(elements.get('setIgnSec').value, '90');
assert.equal(elements.get('setIgnMax').value, '2');
assert.equal(value('autoSecondsValue'), '1分 30秒');
assert.equal(value('autoAttemptsValue'), '2回');
const stale = [...normal]; stale[10] = '180'; stale[17] = '599';
packet(stale);
assert.match(value('espnowStatus'), /途絶/);
assert.equal(value('rTemp'), '--');
assert.equal(value('dTemp'), '--');
assert.equal(value('cooldownRemain'), '9分 59秒');

packet(normal.slice(0, 10));
assert.equal(value('rTemp'), '10.0');
assert.equal(value('dataAge'), '--');
assert.equal(value('fallbackRemain'), '--');
assert.equal(value('ignitionAttempts'), '--');
assert.equal(value('controlMode'), '詳細情報なし');

const malformed = [...normal];
malformed[1] = 'NaN'; malformed[2] = 'Infinity'; malformed[5] = ''; malformed[7] = 'bad'; malformed[8] = 'NaN'; malformed[9] = '';
packet(malformed);
for (const el of elements.values()) assert(!String(el.innerText).includes('NaN'));
assert.equal(value('remainTime'), '--');

run('clearLiveStatus()');
assert.match(value('heaterState'), /不明/);
assert.match(value('autoState'), /不明/);
assert.equal(value('autoOnValue'), '--');
for (const id of ['rTemp', 'dTemp', 'dataAge', 'remainTime', 'controlMode', 'fallbackRemain', 'ignitionAttempts', 'cooldownRemain', 'stopReason']) assert.equal(value(id), '--');
assert(buttons.every(button => button.disabled));

packet(normal);
for (const [id, val] of [['setDur', '60'], ['setOn', '10'], ['setOff', '15'], ['setDuct', '4'], ['setIgnSec', '300'], ['setIgnMax', '3'], ['setCooldown', '600'], ['setStartupDown', '10']]) elements.get(id).value = val;
(async () => {
    run('isSettingsDirty = true; cmdCharacteristic = null; bleDevice = null;');
    assert.equal(await run('saveSettings()'), false);
    assert.equal(run('isSettingsDirty'), true);
    await run('startAutoMode()');
    assert.equal(pendingTimers.size, 0);

    context.writeFailure = async () => { throw new Error('disconnected'); };
    run('bleDevice = {gatt: {connected: true}}; cmdCharacteristic = {writeValue: writeFailure};');
    assert.equal(await run('saveSettings()'), false);
    assert.equal(run('isSettingsDirty'), true);
    assert.equal(pendingTimers.size, 0);

    const writes = [];
    context.writeSuccess = async bytes => writes.push(new TextDecoder().decode(bytes));
    run('cmdCharacteristic = {writeValue: writeSuccess};');
    packet(periodicStatus);
    assert.match(value('autoStartReason'), /すでに自動運転中/);
    assert.match(value('manualOnReason'), /送信できます/);
    assert.equal(elements.get('manualOnBtn').disabled, false);
    const released = run('releaseAutoMode()');
    await acknowledge('A,2');
    assert.equal(await released, true);
    assert.equal(writes.at(-1), 'A,2');
    const delayedReady = [...delayedStatus];
    delayedReady[44] = '0'; delayedReady[45] = '0';
    packet(delayedReady);
    elements.get('autoStartDelay').value = '5';
    run('autoConfigDirty = false; isSettingsDirty = false; renderAutoRunStatus()');
    const delayedStart = run('startAutoMode()');
    await flushWrites();
    const delayedSettings = writes.at(-1);
    assert.match(delayedSettings, /^S,/);
    await acknowledge(delayedSettings);
    await flushWrites();
    assert.equal(writes.at(-1), 'A,1,5');
    await acknowledge('A,1,5');
    assert.equal(await delayedStart, true);
    assert.equal(run('autoStartScheduled'), true);
    const scheduledRelease = run('releaseAutoMode()');
    await acknowledge('A,2');
    assert.equal(await scheduledRelease, true);
    assert.equal(run('autoStartScheduled'), false);
    for (const [id, val] of [['setDur', '60'], ['setOn', '10'], ['setOff', '15'], ['setDuct', '4'],
        ['setIgnSec', '300'], ['setIgnMax', '3'], ['setCooldown', '600'], ['setStartupDown', '10'],
        ['setMode', '1'], ['setCycle', '60'], ['setPeriodicOn', '20'], ['setSensorFallback', '1']])
        elements.get(id).value = val;
    const extendedSave = run('saveSettings()');
    await acknowledge('S,60,10,15,4,300,3,600,10,1,60,20,1');
    assert.equal(await extendedSave, true);
    assert.equal(writes.at(-1), 'S,60,10,15,4,300,3,600,10,1,60,20,1');
    packet(normal);
    for (const [id, val] of [['setDur', '60'], ['setOn', '10'], ['setOff', '15'], ['setDuct', '4'], ['setIgnSec', '300'], ['setIgnMax', '3'], ['setCooldown', '600'], ['setStartupDown', '10']]) elements.get(id).value = val;
    run('isSettingsDirty = true;');
    const acceptedSave = run('saveSettings()');
    assert.equal(run('isSettingsDirty'), true);
    assert.match(value('commandFeedback'), /応答を確認/);
    await acknowledge('S,60,10,15,4,300,3,600,10');
    assert.equal(await acceptedSave, true);
    assert.equal(run('isSettingsDirty'), false);
    assert.equal(writes.at(-1), 'S,60,10,15,4,300,3,600,10');
    assert.equal(pendingTimers.size, 0);

    run('isSettingsDirty = true;');
    const rejectedSave = run('saveSettings()');
    await flushWrites();
    packet(['ERR', 'S,60,10,15,4,300,3,600,10']);
    assert.equal(await rejectedSave, false);
    assert.equal(run('isSettingsDirty'), true);
    assert.match(value('commandFeedback'), /受け付けません/);

    const rejectedStart = run('startAutoMode()');
    await flushWrites();
    packet(['ERR', 'S,60,10,15,4,300,3,600,10']);
    await rejectedStart;
    assert.equal(pendingTimers.size, 0, 'Rejected settings must not schedule A,1');

    const editedSave = run('saveSettings()');
    elements.get('setOn').value = '11';
    await acknowledge('S,60,10,15,4,300,3,600,10');
    assert.equal(await editedSave, true);
    assert.equal(run('isSettingsDirty'), true);
    elements.get('setOn').value = '10';

    const legacySave = run('saveSettings()');
    await acknowledge('60,10,15,4,300,3,600,10');
    assert.equal(await legacySave, true);

    const waiting = run("sendCommand('A,1')");
    await flushWrites();
    const writeCount = writes.length;
    assert.equal(await run("sendCommand('B,2')"), false, 'A second non-stop command must not overlap the first');
    assert.equal(writes.length, writeCount);
    await acknowledge('B,2');
    assert.equal(run('pendingCommand.command'), 'A,1', 'Unrelated ACK must not accept the pending command');
    await acknowledge('A,1');
    assert.equal(await waiting, true);

    const timedOut = run("sendCommand('B,0')");
    await flushWrites();
    const timer = [...pendingTimers.values()][0];
    assert.equal(timer.delay, 5000);
    timer.callback();
    assert.equal(await timedOut, false);
    assert.match(value('commandFeedback'), /応答がありません/);

    const disconnected = run('saveSettings()');
    run('clearLiveStatus()');
    assert.equal(await disconnected, false);
    assert.match(value('commandFeedback'), /接続が切れた/);

    packet(normal);
    elements.get('setDuct').value = '4';
    elements.get('setIgnSec').value = '300';
    elements.get('setIgnMax').value = '3';
    elements.get('setDur').value = '71583';
    const beforeInvalid = writes.length;
    assert.equal(await run('saveSettings()'), false);
    assert.equal(writes.length, beforeInvalid);
    elements.get('setDur').value = '71582';
    const maximumDuration = run('saveSettings()');
    await acknowledge('S,71582,10,15,4,300,3,600,10');
    assert.equal(await maximumDuration, true);

    elements.get('setDur').value = '60';
    run('isSettingsDirty = true;');
    const interruptedStart = run('startAutoMode()');
    await flushWrites();
    const manualOff = run("sendCommand('B,1')");
    await interruptedStart;
    assert.equal(run('isSettingsDirty'), true);
    await acknowledge('S,60,10,15,4,300,3,600,10');
    assert.equal(run('pendingCommand.command'), 'B,1', 'An old settings ACK must not accept the stop');
    await acknowledge('B,1');
    assert.equal(await manualOff, true);
    assert.equal(pendingTimers.size, 0, 'Preempted settings must not schedule automatic start');

    const inflightWrites = [];
    let completeSettingsWrite;
    context.writeSlowSettings = bytes => {
        const command = new TextDecoder().decode(bytes);
        inflightWrites.push(command);
        return command.startsWith('S,') ? new Promise(resolve => { completeSettingsWrite = resolve; }) : Promise.resolve();
    };
    run('cmdCharacteristic = {writeValue: writeSlowSettings};');
    // The start-button serialization test requires the parent to be stopped;
    // keep the fixture aligned with the production guard.
    const readyToStart = [...normal]; readyToStart[3] = '0'; readyToStart[4] = '0';
    packet(readyToStart);
    const inflightStart = run('startAutoMode()');
    await flushWrites();
    assert.deepEqual(inflightWrites, ['S,60,10,15,4,300,3,600,10']);
    const forceStop = run("sendCommand('A,0')");
    await inflightStart;
    await flushWrites();
    assert.deepEqual(inflightWrites, ['S,60,10,15,4,300,3,600,10'], 'STOP must wait for an in-flight GATT write');
    packet(['ACK', 'S,60,10,15,4,300,3,600,10']);
    assert.equal(run('pendingCommand.command'), 'A,0');
    completeSettingsWrite();
    await flushWrites();
    assert.deepEqual(inflightWrites, ['S,60,10,15,4,300,3,600,10', 'A,0']);
    await acknowledge('A,0');
    assert.equal(await forceStop, true);
    assert.equal(pendingTimers.size, 0);
    assert(!inflightWrites.includes('A,1'));

    run('cmdCharacteristic = {writeValue: writeSuccess};');
    const startBeforeContinuation = run('startAutoMode()');
    await flushWrites();
    const writesBeforeStop = writes.length;
    packet(['ACK', 'S,60,10,15,4,300,3,600,10']);
    const stopBeforeStart = run("sendCommand('B,STOP')");
    await startBeforeContinuation;
    await acknowledge('B,STOP');
    assert.equal(await stopBeforeStart, true);
    assert.equal(pendingTimers.size, 0);
    assert.deepEqual(writes.slice(writesBeforeStop), ['B,STOP'], 'STOP after settings ACK must prevent the awaiting start continuation from sending A,1');

    const firstStop = run("sendCommand('B,1')");
    const repeatedStop = run("sendCommand('B,1')");
    await acknowledge('B,1');
    assert.equal(await firstStop, true);
    assert.equal(await repeatedStop, true);

    // Unsaved settings are never silently used by the read-only auto tab.
    packet(normal);
    elements.get('setOn').value = '11';
    documentEvents.get('input')({target: {id: 'setOn'}});
    assert.equal(value('autoOnValue'), '10.0℃');
    assert.match(value('autoSettingsNotice'), /未保存/);
    const writesBeforeUnsaved = writes.length;
    await run('startAutoMode()');
    assert.equal(writes.length, writesBeforeUnsaved);
    const saveDraft = run('saveSettings()');
    await acknowledge('S,60,11,15,4,300,3,600,10');
    assert.equal(await saveDraft, true);
    assert.equal(value('autoOnValue'), '11.0℃');
    assert.equal(run('autoConfigDirty'), false);
    packet(waitingCooldown);
    const activeWaitingCooldown = [...waitingCooldown]; activeWaitingCooldown[3] = '1';
    packet(activeWaitingCooldown);
    assert.match(value('manualOnReason'), /再点火待機中/);
    assert.equal(elements.get('manualOnBtn').disabled, true);
    packet(waitingCooldown);
    const release = run('releaseCooldown()');
    await acknowledge('W,0');
    assert.equal(await release, true);
    packet(normal);
    const beforeReleaseDenied = writes.length;
    assert.equal(await run('releaseCooldown()'), false);
    assert.equal(writes.length, beforeReleaseDenied);
    const otaReadyPacket = [...normal]; otaReadyPacket[2]='10'; otaReadyPacket[3]='0'; otaReadyPacket[4]='0'; otaReadyPacket[29]='1';
    const otaV23 = [...otaReadyPacket]; otaV23[20]='23';
    packet(otaV23);
    assert.equal(elements.get('otaStartBtn').disabled, false);
    assert.match(value('firmwareCompatibility'), /v23/);
    const otaV24 = [...otaReadyPacket]; otaV24[20]='24';
    packet(otaV24);
    assert.equal(elements.get('otaStartBtn').disabled, false);
    assert.match(value('firmwareCompatibility'), /v24/);
    const otaV25 = [...otaReadyPacket]; otaV25[20]='25';
    packet(otaV25);
    assert.equal(elements.get('otaStartBtn').disabled, false);
    assert.match(value('firmwareCompatibility'), /v25/);
    packet(otaReadyPacket);
    assert.equal(elements.get('otaStartBtn').disabled, false);
    assert.match(value('firmwareCompatibility'), /v27/);
    context.receiveSensorConfig({target:{value:new TextEncoder().encode('CFG,WAIT,42')}});
    assert.equal(run('sensorRequestPending'), true);
    packet(otaReadyPacket);
    assert.equal(elements.get('otaStartBtn').disabled, false);
    const otaOffline = [...otaReadyPacket]; otaOffline[1]='nan'; otaOffline[2]='nan'; otaOffline[10]='150'; otaOffline[11]='0'; otaOffline[12]='0'; otaOffline[13]='3';
    packet(otaOffline);
    assert.equal(elements.get('otaStartBtn').disabled, false);
    assert.match(value('otaStatus'), /本体の冷却完了/);
    const otaHot = [...otaReadyPacket]; otaHot[2]='20'; otaHot[29]='0';
    packet(otaHot);
    assert.equal(elements.get('otaStartBtn').disabled, true);
    assert.match(value('otaStatus'), /ダクト温度低下/);
    packet(otaOffline);
    const otaStart = run('startOtaMode()');
    await acknowledge('O,1');
    assert.equal(await otaStart, true);
    assert.equal(elements.get('otaConnection').hidden, false);
    context.receiveSensorConfig({target:{value:new TextEncoder().encode('CFG,FAIL,42,OTA_CANCELLED')}});
    assert.equal(run('sensorRequestPending'), false);
    assert.equal(run('sensorApplied'), null);
    assert.equal(elements.get('sensorConfigStatus').textContent, 'OTAのため中止');
    assert.equal(elements.get('sensorReadBtn').disabled, true);
    const otaWaiting = [...otaReadyPacket]; otaWaiting[28]='2'; otaWaiting[29]='0'; otaWaiting[30]='599';
    packet(otaWaiting);
    assert.equal(value('otaRemain'), '9分 59秒');
    const otaCancel = run('cancelOtaMode()');
    await acknowledge('O,0');
    assert.equal(await otaCancel, true);
    const childReady = [...otaReadyPacket]; childReady[32]='1';
    packet(childReady); assert.equal(elements.get('sensorOtaStartBtn').disabled, false);
    const childStart = run('startSensorOta()'); await acknowledge('Q,1'); assert.equal(await childStart,true);
    const childLocked = [...childReady]; childLocked[31]='3'; childLocked[32]='0'; childLocked[29]='0';
    packet(childLocked); const n = writes.length;
    assert.equal(await run("sendCommand('B,0')"),false); assert.equal(writes.length,n);
    assert.equal(elements.get('sensorOtaReleaseBtn').disabled,true);
    childLocked[33]='1'; packet(childLocked);
    const childRelease = run('releaseSensorOta()'); await acknowledge('Q,2'); assert.equal(await childRelease,true);
    run('clearLiveStatus()');
    assert.equal(elements.get('otaConnection').hidden, true);
    console.log('PASS: sensor/fallback/status parsing, BLE clearing, ACK/ERR and legacy ACK, STOP preemption and GATT serialization, timeout, dirty settings and duration limits.');
})().catch(error => { console.error(error); process.exitCode = 1; });
