classdef tInterfaceCompliance < matlab.unittest.TestCase
    % Interface compliance (interface contracts section 9).
    % For every model referenced from b2z1_top (stubs, placeholders and real
    % models): root inports/outports have exactly the names, bus types and
    % sample times of interfaces/portSpec.m; the model links interfaces.sldd,
    % uses the shared configuration and checks IFACE_VERSION in its InitFcn;
    % controller-side models never touch GroundTruthBus.

    properties (TestParameter)
        Model = tInterfaceCompliance.referencedModels();
    end

    properties
        S
        C
    end

    methods (Static)
        function m = referencedModels()
            S = portSpec();
            m = {};
            for k = 1:numel(S.slots)
                ch = S.slots(k).choices;
                m = [m, ch(strcmp(ch(:, 2), 'model'), 3).']; %#ok<AGROW>
            end
            m = cell2struct(m, matlab.lang.makeValidName(m), 2);
        end
    end

    methods (TestClassSetup)
        function setup(tc)
            tc.S = portSpec();
            dd = Simulink.data.dictionary.open('interfaces.sldd');
            sec = getSection(dd, 'Design Data');
            names = {'TS_CTRL', 'TS_MPC', 'TS_PLAN', 'TS_BALL', 'TS_CAM', 'TS_MAP'};
            for k = 1:numel(names)
                tc.C.(names{k}) = getValue(getEntry(sec, names{k}));
            end
        end
    end

    methods (Test)
        function rootPortsMatchContract(tc, Model)
            slot = tc.slotOf(Model);
            load_system(Model);
            tc.addTeardown(@() close_system(Model, 0));
            tc.checkPorts(Model, 'Inport', slot.in);
            tc.checkPorts(Model, 'Outport', slot.out);
        end

        function outputRatesMatchContract(tc, Model)
            % Compiled sample time of every root outport = producer rate.
            slot = tc.slotOf(Model);
            load_system(Model);
            tc.addTeardown(@() close_system(Model, 0));
            feval(Model, [], [], [], 'compile');
            tc.addTeardown(@() feval(Model, [], [], [], 'term'));
            for i = 1:numel(slot.out)
                row = tc.S.signals(strcmp(tc.S.signals.name, slot.out{i}), :);
                cst = get_param([Model '/' slot.out{i}], 'CompiledSampleTime');
                if iscell(cst), cst = cst{1}; end
                tc.verifyEqual(cst(1), tc.C.(row.Ts{1}), 'AbsTol', 1e-12, ...
                    sprintf('%s/%s output rate', Model, slot.out{i}));
            end
        end

        function linksDictionaryAndConfig(tc, Model)
            load_system(Model);
            tc.addTeardown(@() close_system(Model, 0));
            tc.verifyEqual(get_param(Model, 'DataDictionary'), 'interfaces.sldd');
            cs = getActiveConfigSet(Model);
            tc.verifyClass(cs, 'Simulink.ConfigSetRef');
            tc.verifyEqual(cs.SourceName, 'b2z1_config');
            tc.verifySubstring(get_param(Model, 'InitFcn'), 'checkIfaceVersion');
        end

        function noGroundTruthOnControllerSide(tc, Model)
            if ~ismember(Model, tc.S.noGroundTruth)
                return
            end
            load_system(Model);
            tc.addTeardown(@() close_system(Model, 0));
            hits = find_system(Model, 'LookUnderMasks', 'all', 'FollowLinks', 'on', ...
                'MatchFilter', @Simulink.match.allVariants, 'RegExp', 'on', ...
                'OutDataTypeStr', 'GroundTruthBus');
            tc.verifyEmpty(hits, sprintf('%s uses GroundTruthBus (contract rule 4)', Model));
            refs = find_mdlrefs(Model, 'MatchFilter', @Simulink.match.allVariants, ...
                'ReturnTopModelAsLastElement', false);
            tc.verifyFalse(any(contains(refs, {'b2z1_plant'})), ...
                sprintf('%s references the plant', Model));
            % No block may read a variable that carries ground truth.
            ws = get_param(Model, 'ModelWorkspace');
            tc.verifyFalse(contains(ws.MATLABCode, 'GroundTruthBus'));
        end
    end

    methods (Test, TestTags = {'top'})
        function topSlotsMatchSpec(tc)
            mdl = 'b2z1_top';
            load_system(mdl);
            tc.addTeardown(@() close_system(mdl, 0));
            for k = 1:numel(tc.S.slots)
                slot = tc.S.slots(k);
                p = [mdl '/' slot.name];
                tc.verifyEqual(get_param(p, 'Variant'), 'on', slot.name);
                ins = find_system(p, 'SearchDepth', 1, 'BlockType', 'Inport');
                outs = find_system(p, 'SearchDepth', 1, 'BlockType', 'Outport');
                tc.verifyEqual(reshape(get_param(ins, 'Name'), 1, []), reshape(slot.in, 1, []), [slot.name ' inputs']);
                tc.verifyEqual(reshape(get_param(outs, 'Name'), 1, []), reshape(slot.out, 1, []), [slot.name ' outputs']);
                labels = slot.choices(:, 1).';
                ch = get_param(p, 'Variants');
                tc.verifyEqual(sort({ch.Name}), sort(labels), [slot.name ' choices']);
            end
        end
    end

    methods
        function slot = slotOf(tc, mdl)
            for k = 1:numel(tc.S.slots)
                if any(strcmp(tc.S.slots(k).choices(:, 3), mdl))
                    slot = tc.S.slots(k);
                    if isfield(tc.S.portOverride, mdl)
                        slot.in = tc.S.portOverride.(mdl).in;
                        slot.out = tc.S.portOverride.(mdl).out;
                    end
                    return
                end
            end
            error('Model %s is not in portSpec', mdl);
        end

        function checkPorts(tc, mdl, type, expected)
            blks = find_system(mdl, 'SearchDepth', 1, 'BlockType', type);
            nums = str2double(get_param(blks, 'Port'));
            [~, order] = sort(nums);
            blks = blks(order);
            names = get_param(blks, 'Name');
            if ischar(names), names = {names}; end
            tc.verifyEqual(names(:).', expected(:).', sprintf('%s %s names/order', mdl, type));
            for i = 1:min(numel(blks), numel(expected))
                row = tc.S.signals(strcmp(tc.S.signals.name, expected{i}), :);
                tc.verifyEqual(get_param(blks{i}, 'OutDataTypeStr'), ['Bus: ' row.bus{1}], ...
                    sprintf('%s/%s bus type', mdl, expected{i}));
                if strcmp(type, 'Inport')
                    tc.verifyEqual(get_param(blks{i}, 'BusOutputAsStruct'), 'on', ...
                        sprintf('%s/%s must be a nonvirtual bus', mdl, expected{i}));
                    ts = get_param(blks{i}, 'SampleTime');
                    tc.verifyEqual(tc.evalTs(ts), tc.C.(row.Ts{1}), ...
                        sprintf('%s/%s sample time', mdl, expected{i}));
                end
            end
        end

        function v = evalTs(tc, s)
            if isfield(tc.C, s)
                v = tc.C.(s);
            else
                v = str2double(s);
            end
        end
    end
end
