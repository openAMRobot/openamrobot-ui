// Validate the model before URDFLoader starts asynchronous resource requests.
export function validateModelResources(text, packages) {
 const doc=new DOMParser().parseFromString(text,"application/xml");
 if(doc.querySelector("parsererror") || doc.documentElement.tagName!=="robot") throw new Error("Invalid robot description XML");
 for(const element of doc.querySelectorAll("mesh, texture")) {
   const file=element.getAttribute("filename") || "";
   if(!file.trim()) throw new Error("Model resource filename is missing");
   if(file.startsWith("package://")) {
     const packageName=file.slice(10).split("/")[0];
     if(!Object.prototype.hasOwnProperty.call(packages || {},packageName)) throw new Error(`Model resource package unavailable: ${packageName}`);
   }
 }
}
export const resourceStage = (errors) => errors.length ? "degraded" : "ready";
