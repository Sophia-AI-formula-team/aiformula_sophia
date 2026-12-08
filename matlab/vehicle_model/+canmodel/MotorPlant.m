classdef MotorPlant < handle
    % Port of the hash-verified late Unity AIFormulaMotorPlant.cs.
    % Public RPM order is [right,left]. Observed RPM is NOT an input.
    properties (SetAccess=private)
        p
        mean = single(0)
        difference = single(0)
        shaftRpm = single([0,0])
        releaseActive = false
        releaseElapsed = 0
        forward = 0
        yawLeft = 0
        lastScale = 1
        releaseMean = 0
        releaseDifference = 0
    end
    methods
        function obj = MotorPlant(parameters)
            obj.p = parameters;
            fields = fieldnames(parameters);
            for i=1:numel(fields)
                if isnumeric(parameters.(fields{i}))
                    obj.p.(fields{i}) = single(parameters.(fields{i}));
                end
            end
            if ~isnumeric(obj.p.response)
                obj.p.response = single(2);
            end
        end
        function observeBody(obj,state)
            R=canmodel.rotation(state.rootQuaternion);
            obj.forward=dot(state.velocity(1:3),R(:,3));
            obj.yawLeft=-dot(state.velocity(4:6),R(:,2));
        end
        function reset(obj)
            obj.mean=single(0); obj.difference=single(0);
            obj.shaftRpm=single([0,0]); obj.clearRelease();obj.forward=0;obj.yawLeft=0;obj.lastScale=1;
        end
        function rpm = step(obj,right,left,dt)
            dt=single(dt); p=obj.p;
            if ~isfinite(dt) || dt<=0
                error('canmodel:TimeStep','dt must be finite and positive.');
            end
            if p.response==0
                obj.clearRelease(); obj.shaftRpm=single([right,left]);
                rpm=obj.shaftRpm; return
            end
            assert(any(p.response==[1,2]),'Invalid response enum.');
            fields=struct2cell(p);
            values=[fields{:}];
            assert(all(isfinite(values)) && p.commonGain>0 && p.differentialGain>=0 && ...
                p.commonTimeConstant>=0 && p.differentialTimeConstant>=0 && p.shaftDeadbandRpm>=0 && ...
                p.negativeSlope>=0 && p.positiveSlope>=0 && p.positiveExponent>=.1 && p.positiveExponent<=8 && ...
                p.neutralReleaseDecelerationRpmPerSecond>=0 && p.neutralReleaseDelaySeconds>=0,...
                'Invalid identified motor plant parameters.');
            common=single(.5)*(single(right)+single(left));
            differential=single(right)-single(left);
            if p.response==2 && p.neutralReleaseDecelerationRpmPerSecond>0 && abs(common)<=1
                if ~obj.releaseActive
                    obj.releaseActive=true; obj.releaseElapsed=0;
                    obj.releaseMean=.5*(double(obj.shaftRpm(1))+double(obj.shaftRpm(2)));
                    obj.releaseDifference=double(obj.shaftRpm(1))-double(obj.shaftRpm(2));
                end
                obj.releaseElapsed=obj.releaseElapsed+double(dt);
                active=max(0,obj.releaseElapsed-double(p.neutralReleaseDelaySeconds));
                magnitude=max(abs(obj.releaseMean),.5*abs(obj.releaseDifference));
                scale=0;
                if magnitude>0
                    scale=max(0,1-double(p.neutralReleaseDecelerationRpmPerSecond)*active/magnitude);
                end
                obj.mean=single(obj.releaseMean*scale);
                obj.difference=single(obj.releaseDifference*scale);
                rpm=single([obj.releaseMean+.5*obj.releaseDifference,...
                    obj.releaseMean-.5*obj.releaseDifference]*scale);
                if max(abs(rpm))<p.shaftDeadbandRpm
                    rpm=single([0,0]); obj.mean=single(0); obj.difference=single(0);
                end
            else
                obj.clearRelease();
                commonTarget=p.commonGain*common;
                differenceTarget=p.differentialGain*differential+p.commonToDifferential*common;
                if p.response==2
                    q=single(0);
                    if abs(common)>1, q=min(max(differential/common,single(-1.5)),single(1.5)); end
                    x=q-p.straightRatio;
                    differenceTarget=single(0);
                    if abs(common)>1
                        commonTarget=commonTarget+common*(p.commonNegativeSlope*min(x,single(0))+...
                            p.commonPositiveSlope*max(x,single(0)));
                        differenceTarget=common*(p.differentialBias+...
                            p.negativeSlope*min(x,single(0))+...
                            p.positiveSlope*max(x,single(0))^p.positiveExponent);
                    end
                end
                assert(all(isfinite([commonTarget,differenceTarget])),'Nonfinite motor target.');
                obj.mean=canmodel.MotorPlant.filter(obj.mean,commonTarget,p.commonTimeConstant,dt);
                obj.difference=canmodel.MotorPlant.filter(obj.difference,differenceTarget,p.differentialTimeConstant,dt);
                rpm=[obj.mean+single(.5)*obj.difference,obj.mean-single(.5)*obj.difference];
                rpm(abs(rpm)<p.shaftDeadbandRpm)=single(0);
            end
            assert(all(isfinite(rpm)),'Nonfinite motor response.');
            obj.shaftRpm=rpm;
        end
    end
    methods (Access=private)
        function clearRelease(obj)
            obj.releaseActive=false; obj.releaseElapsed=0;
            obj.releaseMean=0; obj.releaseDifference=0;
        end
    end
    methods (Static,Access=private)
        function value=filter(value,target,tau,dt)
            if tau<=0, value=target; return; end
            % Mathf.Exp calls System.Math.Exp (double) then casts to float.
            blend=single(exp(double(-dt/tau)));
            value=target+(value-target)*min(max(blend,single(0)),single(1));
        end
    end
end
